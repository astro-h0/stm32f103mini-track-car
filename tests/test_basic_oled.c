/**
 * @file    test_basic_oled.c
 * @brief   初级地图 OLED 分支联调：下坡起步、十字去抖/计数、路线表显示、
 *          直行通过路口、时间实时刷新（不依赖硬件，假 I2C 抓 OLED 显存）。
 */
#include <stdio.h>
#include <string.h>

#include "app.h"
#include "board.h"
#include "config.h"
#include "route.h"
#include "run_timer.h"
#include "display.h"

void stub_advance(uint32_t ms);
void stub_set_mask(uint8_t mask);
void stub_set_key(int pressed);
int16_t stub_pwm(uint8_t ch);
int stub_braked(uint8_t ch);
const uint8_t *stub_oled_fb(void);
void stub_oled_reset(void);

#define FB_SIZE (128u * 8u)
#define FB_PAGE 128u

#define ARM_TICKS_MS \
    (((KEY_DEBOUNCE_MS + CONTROL_PERIOD_MS - 1u) / CONTROL_PERIOD_MS) * CONTROL_PERIOD_MS)

#if MOTOR_LR_SWAP
#define PWM_L_CH 1u
#define PWM_R_CH 0u
#else
#define PWM_L_CH 0u
#define PWM_R_CH 1u
#endif

static int s_checks;
static int s_fails;

static void check(int ok, const char *expression, int line)
{
    s_checks++;
    if (!ok) {
        printf("FAIL line %d: %s (state=%d p=%u t=%lu ms)\n",
               line, expression, (int)app_state(), (unsigned)app_cross_count(),
               (unsigned long)millis());
        s_fails++;
    }
}

#define CHECK(condition) check((condition) != 0, #condition, __LINE__)

static void feed(uint8_t mask, uint32_t duration_ms)
{
    uint32_t elapsed;

    stub_set_mask(mask);
    for (elapsed = 0u; elapsed < duration_ms; elapsed += CONTROL_PERIOD_MS) {
        stub_advance(CONTROL_PERIOD_MS);
        app_tick();
    }
}

static int duty_of(int speed)
{
    if (speed < 0) {
        speed = -speed;
    }
    return (int)((int32_t)speed * PWM_ARR / 1000);
}

static int pwm_l(void) { return (int)stub_pwm(PWM_L_CH); }
static int pwm_r(void) { return (int)stub_pwm(PWM_R_CH); }

static int region_ink(const uint8_t *fb, int y0, int y1)
{
    int x;
    int y;
    int n = 0;

    for (y = y0; y < y1; y++) {
        for (x = 0; x < 128; x++) {
            n += (fb[(y / 8) * FB_PAGE + x] >> (y % 8)) & 1;
        }
    }
    return n;
}

/* 进度行所在的页 3/4（y=24..39）；状态条页 7（y=56..63）；时间区页 0/1。 */
static int progress_differs(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a + 3u * FB_PAGE, b + 3u * FB_PAGE, 2u * FB_PAGE) != 0;
}

static int status_differs(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a + 7u * FB_PAGE, b + 7u * FB_PAGE, FB_PAGE) != 0;
}

static uint32_t begin_run(void)
{
    uint32_t t_start;

    stub_set_key(0);
    stub_set_mask(0x07u);
    stub_oled_reset();
    app_init();
    app_tick();
    CHECK(app_state() == ST_INIT);
    CHECK(stub_pwm(0) == 0 && stub_pwm(1) == 0);

    feed(0x07u, INIT_MS);
    CHECK(app_state() == ST_ARM);
    CHECK(run_timer_is_running() == 0u);

    stub_set_key(1);
    feed(0x07u, ARM_TICKS_MS);
    stub_set_key(0);
    t_start = millis();                  /* K1 消抖完成那一拍起表 */
    CHECK(app_state() == ST_DOWNHILL);
    CHECK(app_cross_count() == 0u);
    CHECK(app_fwd_laps() == 0u);
    CHECK(run_timer_is_running() == 1u);

    feed(0x07u, CONTROL_PERIOD_MS);      /* 下坡首拍输出 */
    CHECK(pwm_l() == duty_of(DESCENT_PWM));
    CHECK(pwm_r() == duty_of(DESCENT_PWM));
    return t_start;
}

static void arm_after_clear(void)
{
    feed(0x02u, CROSS_REARM_MS + CONTROL_PERIOD_MS);
}

/* 直行通过一个十字：去抖确认 -> ST_GO_STRAIGHT 保持同速 -> 回 ST_TRACK -> 武装。 */
static void pass_straight(uint8_t expect_p, const uint8_t *prev_fb)
{
    uint8_t now_fb[FB_SIZE];

    memcpy(now_fb, stub_oled_fb(), sizeof(now_fb));

    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);
    CHECK(app_state() == ST_GO_STRAIGHT);

    /* 路口确认当拍进度行已刷新（P=xx 指令），底部状态条变为 GO。 */
    {
        const uint8_t *cur = stub_oled_fb();
        CHECK(progress_differs(prev_fb, cur));
        CHECK(status_differs(prev_fb, cur));
        CHECK(region_ink(cur, 24, 40) > 0);
        CHECK(region_ink(cur, 56, 64) > 0);
    }

    /* 一直压在全黑上直到直行保持结束：只计一次，期间两轮同速不理会左右探头。 */
    feed(0x07u, STRAIGHT_HOLD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == expect_p);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

/* 跑到 p3（左上角，路线表指令 LEFT）并确认，返回确认后的显存快照。 */
static void test_oled_and_downhill(void)
{
    uint32_t start_ms = begin_run();
    uint8_t fb_p2[FB_SIZE];
    uint8_t fb_p3[FB_SIZE];
    uint8_t time_before[2u * FB_PAGE];

    printf("basic oled: downhill -> track -> crosses -> time/status/progress on OLED\n");

    /* 仍压在起点 T 标上：不计数、保持低速下坡。 */
    feed(0x07u, 300u);
    CHECK(app_state() == ST_DOWNHILL);
    CHECK(app_cross_count() == 0u);
    CHECK(pwm_l() == duty_of(DESCENT_PWM));
    CHECK(pwm_r() == duty_of(DESCENT_PWM));

    /* 离开 T 标：连续非全黑 150ms 后切普通循迹（武装），不把起点算成十字。 */
    feed(0x02u, CROSS_REARM_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_DOWNHILL);
    feed(0x02u, 3u * CONTROL_PERIOD_MS);    /* 跨过 150ms 武装并进入 TRACK 首拍 */
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 0u);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));

    /* 运行时顶部时间随计时刷新。 */
    memcpy(time_before, stub_oled_fb(), sizeof(time_before));
    feed(0x02u, 150u);
    CHECK(memcmp(time_before, stub_oled_fb(), sizeof(time_before)) != 0);
    CHECK(run_timer_elapsed_ms(millis()) == millis() - start_ms);

    /* 去抖：只黑 6ms 不算十字；回到白地后重新计时仍不算。 */
    feed(0x07u, CROSS_DEBOUNCE_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 0u);
    feed(0x02u, CONTROL_PERIOD_MS);
    feed(0x07u, CROSS_DEBOUNCE_MS - CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 0u);
    feed(0x02u, CONTROL_PERIOD_MS);

    memcpy(fb_p2, stub_oled_fb(), sizeof(fb_p2));
    pass_straight(1u, fb_p2);                /* p1 STRAIGHT */
    memcpy(fb_p2, stub_oled_fb(), sizeof(fb_p2));
    pass_straight(2u, fb_p2);                /* p2 STRAIGHT */

    /* p3 = 左上角 LEFT：本分支按直行占位，但进度行必须已经显示 LEFT。 */
    memcpy(fb_p2, stub_oled_fb(), sizeof(fb_p2));
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 3u);
    CHECK(app_state() == ST_GO_STRAIGHT);
    memcpy(fb_p3, stub_oled_fb(), sizeof(fb_p3));
    CHECK(progress_differs(fb_p2, fb_p3));   /* 上一格 P=02 STRAIGHT -> P=03 LEFT */
    CHECK(status_differs(fb_p2, fb_p3));     /* TRACK -> GO */

    /* 直行保持结束回普通循迹；时间一直在走，未停表。 */
    feed(0x07u, STRAIGHT_HOLD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 3u);
    CHECK(run_timer_is_running() == 1u);
    CHECK(app_fault_code() == 0u);
}

int main(void)
{
    test_oled_and_downhill();
    printf("test_basic_oled: %s (%d checks, %d failures)\n",
           s_fails ? "FAIL" : "PASS", s_checks, s_fails);
    return s_fails ? 1 : 0;
}