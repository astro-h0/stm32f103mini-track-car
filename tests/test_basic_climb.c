/**
 * @file    test_basic_climb.c
 * @brief   复杂地图上坡分支联调：p8 后进入定时直行（完全忽略循迹探头），
 *          满 CLIMB_RUN_MS 当拍停表抱闸、ST_DONE 冻结时间与制动保持。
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
int stub_reversed(uint8_t ch);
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
        printf("FAIL line %d: %s (state=%d p=%u laps=%u pwm=%d/%d fault=%d)\n",
               line, expression, (int)app_state(), (unsigned)app_cross_count(),
               (unsigned)app_fwd_laps(), (int)stub_pwm(0), (int)stub_pwm(1),
               (int)app_fault_code());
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

static int status_differs(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a + 7u * FB_PAGE, b + 7u * FB_PAGE, FB_PAGE) != 0;
}

/* ---------------- 跑到 p8（复用转弯分支的路线行为） ---------------- */

static uint32_t begin_track(void)
{
    uint32_t t_start;

    stub_set_key(0);
    stub_set_mask(0x07u);
    stub_oled_reset();
    app_init();
    app_tick();
    CHECK(app_state() == ST_INIT);

    feed(0x07u, INIT_MS);
    CHECK(app_state() == ST_ARM);

    stub_set_key(1);
    feed(0x07u, ARM_TICKS_MS);
    stub_set_key(0);
    t_start = millis();
    CHECK(app_state() == ST_DOWNHILL);
    CHECK(run_timer_is_running() == 1u);

    feed(0x02u, CROSS_REARM_MS + 3u * CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 0u);
    return t_start;
}

static void arm_after_clear(void)
{
    feed(0x02u, CROSS_REARM_MS + CONTROL_PERIOD_MS);
}

static void pass_straight(uint8_t expect_p)
{
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);
    CHECK(app_state() == ST_GO_STRAIGHT);

    feed(0x07u, STRAIGHT_HOLD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == expect_p);

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

/* 左转后直接喂中线压黑：3 拍内找回中线回 ST_TRACK/ST_TRACK_SLOW
 * （方向细节由 test_basic_turn 覆盖）。 */
static void pass_left_turn(uint8_t expect_p, uint8_t slow_after)
{
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);
    if (expect_p == 5u) {
        CHECK(app_state() == ST_PRE_LEFT);
        feed(0x00u, P5_PRE_LEFT_MS);
    }
    CHECK(app_state() == ST_TURN_LEFT);

    feed(0x00u, TURN90_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);

    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(app_state() == (slow_after ? ST_TRACK_SLOW : ST_TRACK));
    CHECK(app_cross_count() == expect_p);

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

/* 走完整条平路线到 p8 确认 ROUTE_CLIMB（确认当拍即 s_enter），返回起步时刻。 */
static uint32_t run_to_p8_climb(void)
{
    uint32_t start_ms = begin_track();

    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u, 0u);
    pass_left_turn(4u, 1u);   /* p4 后进入复杂曲线慢速闭环段 */
    pass_left_turn(5u, 0u);   /* p5 出复杂段恢复普通速度 */
    pass_straight(6u);
    pass_straight(7u);

    /* CROSS_DEBOUNCE_MS + 1 拍：确认十字恰好落在最后一拍，返回时刚进 ST_CLIMB 尚未输出。 */
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 8u);
    CHECK(app_state() == ST_CLIMB);
    CHECK(app_fwd_laps() == 0u);
    return start_ms;
}

static void test_climb_timed_straight_ignores_sensors(void)
{
    uint32_t start_ms;
    uint32_t t_enter;
    uint32_t t_stop;
    uint32_t frozen;

    printf("complex climb: p8 -> timed straight CLIMB_PWM (%u ms), sensors ignored\n",
           (unsigned)CLIMB_RUN_MS);

    start_ms = run_to_p8_climb();
    t_enter = millis();
    t_stop = t_enter + CLIMB_RUN_MS;
    CHECK(app_fault_code() == 0u);
    CHECK(run_timer_is_running() == 1u);

    /* 冲坡全程故意喂各种探头状态（全黑/左+中/左/全白/右/中/右+中），
     * 都不应触发停车、也不做任何差速：两轮恒为 CLIMB_PWM。 */
    {
        struct {
            uint8_t mask;
            uint32_t ms;
        } seq[] = {
            { 0x07u, 60u },   /* 仍在 p8 全黑区也不停 */
            { 0x06u, 60u },   /* 左+中压黑也不停 */
            { 0x04u, 60u },   /* 只有左压黑也不停 */
            { 0x00u, 200u },  /* 全白（上坡板丢线）继续直行 */
            { 0x02u, 200u },
            { 0x01u, 60u },
            { 0x03u, 60u },
        };
        unsigned i;
        uint32_t used = 0u;

        for (i = 0u; i < (unsigned)(sizeof(seq) / sizeof(seq[0])); i++) {
            feed(seq[i].mask, seq[i].ms);
            used += seq[i].ms;
            CHECK(app_state() == ST_CLIMB);
            CHECK(app_fwd_laps() == 0u);
            CHECK(pwm_l() == duty_of(CLIMB_PWM));
            CHECK(pwm_r() == duty_of(CLIMB_PWM));
            CHECK(!stub_reversed(PWM_L_CH) && !stub_reversed(PWM_R_CH));
        }

        /* 剩余时间继续任意探头状态，直到满 CLIMB_RUN_MS 前 1 拍仍是直行。 */
        feed(0x07u, CLIMB_RUN_MS - CONTROL_PERIOD_MS - used);
        CHECK(app_state() == ST_CLIMB);
        CHECK(app_fwd_laps() == 0u);
        CHECK(run_timer_is_running() == 1u);
        CHECK(pwm_l() == duty_of(CLIMB_PWM));
        CHECK(pwm_r() == duty_of(CLIMB_PWM));
    }

    /* 满 CLIMB_RUN_MS 当拍停表、短路抱闸、圈数置 1（不受探头影响）。 */
    feed(0x04u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_STOP);
    CHECK(app_fwd_laps() == 1u);
    CHECK(app_cross_count() == 8u);
    CHECK(app_fault_code() == 0u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(stub_braked(0) && stub_braked(1));
    CHECK(stub_reversed(0) == 0 && stub_reversed(1) == 0);
    frozen = run_timer_elapsed_ms(millis());
    CHECK(frozen == t_stop - start_ms);

    /* 抱闸保持 BRAKE_HOLD_MS：持续短路制动、时间不涨。 */
    feed(0x02u, BRAKE_HOLD_MS / 2u);
    CHECK(app_state() == ST_STOP);
    CHECK(stub_braked(0) && stub_braked(1));
    CHECK(run_timer_elapsed_ms(millis()) == frozen);

    feed(0x02u, BRAKE_HOLD_MS);
    CHECK(app_state() == ST_DONE);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
#if CLIMB_HOLD_PWM > 0
    CHECK(pwm_l() == duty_of(CLIMB_HOLD_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_HOLD_PWM));
#else
    CHECK(stub_braked(0) && stub_braked(1));
#endif

    /* ST_DONE 保持：任意探头抖动、持续 500ms 都停稳且时间冻结。 */
    feed(0x07u, 200u);
    CHECK(app_state() == ST_DONE);
    feed(0x04u, 150u);
    CHECK(app_state() == ST_DONE);
    feed(0x02u, 150u);
    CHECK(app_state() == ST_DONE);
    CHECK(app_fwd_laps() == 1u);
    CHECK(app_cross_count() == 8u);
    CHECK(app_fault_code() == 0u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
#if CLIMB_HOLD_PWM > 0
    CHECK(pwm_l() == duty_of(CLIMB_HOLD_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_HOLD_PWM));
#else
    CHECK(stub_braked(0) && stub_braked(1));
#endif
}

static void test_climb_oled_status(void)
{
    uint8_t fb_p7[FB_SIZE];
    uint8_t fb_p8[FB_SIZE];
    uint32_t start_ms = begin_track();

    printf("complex climb: OLED progress/status show CLIMB at p8, STOP after timed stop\n");

    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u, 0u);
    pass_left_turn(4u, 1u);
    pass_left_turn(5u, 0u);
    pass_straight(6u);
    pass_straight(7u);
    memcpy(fb_p7, stub_oled_fb(), sizeof(fb_p7));

    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_CLIMB);
    memcpy(fb_p8, stub_oled_fb(), sizeof(fb_p8));
    CHECK(status_differs(fb_p7, fb_p8));      /* 状态条 TRACK -> CLIMB */

    feed(0x00u, CLIMB_RUN_MS);
    CHECK(app_state() == ST_STOP);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(millis()) == millis() - start_ms);
    {
        uint8_t fb_stop[FB_SIZE];
        memcpy(fb_stop, stub_oled_fb(), sizeof(fb_stop));
        CHECK(status_differs(fb_p8, fb_stop));  /* 状态条 CLIMB -> STOP */
    }
}

int main(void)
{
    test_climb_timed_straight_ignores_sensors();
    test_climb_oled_status();
    printf("test_basic_climb: %s (%d checks, %d failures)\n",
           s_fails ? "FAIL" : "PASS", s_checks, s_fails);
    return s_fails ? 1 : 0;
}