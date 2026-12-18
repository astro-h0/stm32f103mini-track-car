/**
 * @file    test_basic_climb.c
 * @brief   初级地图上坡分支联调：p11 后进入上坡、p11 全黑不误停、T 标武装时序、
 *          上坡弱修正输出、T 标去抖停表抱闸、ST_DONE 冻结时间与制动保持。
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

/* ---------------- 跑到 p11（复用转弯分支的路线行为） ---------------- */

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

/* 左转后直接喂中线压黑：3 拍内找回中线回 ST_TRACK（方向细节由 test_basic_turn 覆盖）。 */
static void pass_left_turn(uint8_t expect_p)
{
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);
    CHECK(app_state() == ST_TURN_LEFT);

    feed(0x00u, TURN90_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);

    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == expect_p);

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

/* 走完整条平路线到 p11 确认 ROUTE_CLIMB，返回起步时刻用于核对计时冻结。 */
static uint32_t run_to_p11_climb(void)
{
    uint32_t start_ms = begin_track();

    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u);
    pass_straight(4u);
    pass_straight(5u);
    pass_left_turn(6u);
    pass_straight(7u);
    pass_straight(8u);
    pass_straight(9u);
    pass_straight(10u);

    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 11u);
    CHECK(app_state() == ST_CLIMB);
    return start_ms;
}

static void test_climb_entry_and_arm(void)
{
    uint8_t fb_p10[FB_SIZE];
    uint8_t fb_p11[FB_SIZE];
    uint32_t start_ms;

    printf("basic climb: p11 -> CLIMB, p11 black does not stop, T armed only after leaving\n");

    /* 先跑到 p10 末尾，快照 OLED 后确认 p11。 */
    start_ms = begin_track();
    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u);
    pass_straight(4u);
    pass_straight(5u);
    pass_left_turn(6u);
    pass_straight(7u);
    pass_straight(8u);
    pass_straight(9u);
    pass_straight(10u);
    memcpy(fb_p10, stub_oled_fb(), sizeof(fb_p10));

    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 11u);
    CHECK(app_state() == ST_CLIMB);
    CHECK(app_fwd_laps() == 0u);             /* 到 T 标才计完成圈数 */
    CHECK(app_fault_code() == 0u);
    CHECK(run_timer_is_running() == 1u);
    memcpy(fb_p11, stub_oled_fb(), sizeof(fb_p11));
    CHECK(status_differs(fb_p10, fb_p11));   /* 状态条 GO/TRACK -> CLIMB */

    /* 仍压在 p11 全黑上 300ms：绝不能当终点 T 标停车，按 CLIMB_PWM 同速通过。 */
    feed(0x07u, 300u);
    CHECK(app_state() == ST_CLIMB);
    CHECK(app_fwd_laps() == 0u);
    CHECK(run_timer_is_running() == 1u);
    CHECK(pwm_l() == duty_of(CLIMB_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_PWM));

    /* 离开 p11 不久（不足 CLIMB_ARM_MS）又压到黑：未武装，也不得停车。 */
    feed(0x02u, CLIMB_ARM_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_CLIMB);
    feed(0x07u, 100u);
    CHECK(app_state() == ST_CLIMB);
    CHECK(app_fwd_laps() == 0u);
    CHECK(run_timer_is_running() == 1u);

    /* 连续非全黑满 CLIMB_ARM_MS 后才武装，之后 T 标才会触发停车。 */
    feed(0x02u, CLIMB_ARM_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_CLIMB);

    /* 武装后第一次读到三路全黑（压上 T 标）当拍立即停表、抱闸，不去抖延时。 */
    {
        uint32_t t_stop = millis() + CONTROL_PERIOD_MS;
        feed(0x07u, CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_STOP);
        CHECK(app_fwd_laps() == 1u);
        CHECK(app_fault_code() == 0u);
        CHECK(run_timer_is_running() == 0u);
        CHECK(stub_braked(0) && stub_braked(1));
        CHECK(run_timer_elapsed_ms(millis()) == t_stop - start_ms);
    }
}

static void test_climb_steering(void)
{
    uint32_t start_ms = run_to_p11_climb();

    printf("basic climb: weak differential steering at CLIMB_PWM\n");

    /* 驶离 p11 并武装。 */
    feed(0x02u, CLIMB_ARM_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_CLIMB);

    /* 居中：两轮同速主速度。 */
    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_PWM));

    /* 全白：直上，不乱转。 */
    feed(0x00u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_PWM));

    /* 0x03（左+中）：左轮降速到 CLIMB_STEER_SLOW，右轮保持主速度，不反转。 */
    feed(0x03u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_STEER_SLOW));
    CHECK(pwm_r() == duty_of(CLIMB_PWM));
    CHECK(!stub_reversed(PWM_L_CH));
    CHECK(!stub_reversed(PWM_R_CH));

    /* 0x01（只剩左）：左轮降到 CLIMB_STEER_HARD，仍正转不反打，右轮主速度。 */
    feed(0x01u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_STEER_HARD));
    CHECK(pwm_r() == duty_of(CLIMB_PWM));
    CHECK(!stub_reversed(PWM_L_CH));

    /* 右侧对称。 */
    feed(0x06u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_STEER_SLOW));

    feed(0x04u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(CLIMB_PWM));
    CHECK(pwm_r() == duty_of(CLIMB_STEER_HARD));
    CHECK(!stub_reversed(PWM_R_CH));

    CHECK(app_state() == ST_CLIMB);
    CHECK(run_timer_is_running() == 1u);
    CHECK(run_timer_elapsed_ms(millis()) == millis() - start_ms);
}

static void test_climb_stop_and_hold(void)
{
    uint32_t start_ms = run_to_p11_climb();
    uint32_t frozen;

    printf("basic climb: T mark stop -> brake -> DONE hold and frozen time\n");

    feed(0x02u, CLIMB_ARM_MS + CONTROL_PERIOD_MS);   /* 武装 */
    CHECK(app_state() == ST_CLIMB);

    /* 压上 T 标：第一拍全黑立即停表抱闸（无去抖延时）。 */
    {
        uint32_t t_stop = millis() + CONTROL_PERIOD_MS;
        feed(0x07u, CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_STOP);
        CHECK(app_fwd_laps() == 1u);
        CHECK(app_cross_count() == 11u);
        CHECK(app_fault_code() == 0u);
        CHECK(run_timer_is_running() == 0u);
        CHECK(stub_braked(0) && stub_braked(1));
        CHECK(stub_reversed(0) == 0 && stub_reversed(1) == 0);
        frozen = run_timer_elapsed_ms(millis());
        CHECK(frozen == t_stop - start_ms);
    }

    /* 抱闸保持 BRAKE_HOLD_MS：期间持续短路制动、时间不涨。 */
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

    /* ST_DONE 保持：传感器任意抖动、持续 500ms 也保持停稳与原时间。 */
    feed(0x07u, 200u);
    CHECK(app_state() == ST_DONE);
    feed(0x04u, 150u);
    CHECK(app_state() == ST_DONE);
    feed(0x02u, 150u);
    CHECK(app_state() == ST_DONE);
    CHECK(app_fwd_laps() == 1u);
    CHECK(app_cross_count() == 11u);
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

int main(void)
{
    test_climb_entry_and_arm();
    test_climb_steering();
    test_climb_stop_and_hold();
    printf("test_basic_climb: %s (%d checks, %d failures)\n",
           s_fails ? "FAIL" : "PASS", s_checks, s_fails);
    return s_fails ? 1 : 0;
}