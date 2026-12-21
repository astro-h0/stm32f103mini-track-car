/**
 * @file    test_basic_turn.c
 * @brief   复杂地图转弯联调：整条 8 路口路线（p3/p4/p5 左转 90° + 找线）、
 *          p4 后复杂曲线低速闭环循迹与 p5 出弯恢复普通速度、
 *          过冲回正、找线超时故障 2、p8 上坡定时直行停车。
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

/* 上电 -> 自检 -> K1 起步（起点压在 P3 坡道顶 T 标全黑上）-> 下坡 -> 进 TRACK 并武装。 */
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
    t_start = millis();                  /* K1 消抖完成那一拍起表 */
    CHECK(app_state() == ST_DOWNHILL);
    CHECK(run_timer_is_running() == 1u);

    feed(0x07u, 300u);                   /* 仍压在起点 T 标上：不计数、低速下坡 */
    CHECK(app_state() == ST_DOWNHILL);
    CHECK(app_cross_count() == 0u);
    CHECK(pwm_l() == duty_of(DESCENT_PWM));
    CHECK(pwm_r() == duty_of(DESCENT_PWM));

    /* 离开 T 标，连续非全黑 150ms -> ST_TRACK 并已武装。 */
    feed(0x02u, CROSS_REARM_MS + 3u * CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 0u);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));
    return t_start;
}

static void arm_after_clear(void)
{
    feed(0x02u, CROSS_REARM_MS + CONTROL_PERIOD_MS);
}

/* 直行通过一个十字：去抖确认 -> ST_GO_STRAIGHT 保持同速 -> 回 ST_TRACK -> 武装。 */
static void pass_straight(uint8_t expect_p)
{
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);
    CHECK(app_state() == ST_GO_STRAIGHT);

    /* 一直压在全黑上直到直行保持结束：只计一次，期间两轮同速忽略左右探头。 */
    feed(0x07u, STRAIGHT_HOLD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == expect_p);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

/* 左转 90°：确认 -> 原地差速旋转 TURN90_MS -> 中线压黑找回 -> 回普通循迹
 * （slow_after=1 时进入 ST_TRACK_SLOW 慢速闭环循迹）-> 武装。
 * 注意：本车 TURN_MIRROR=1（循迹链路左右整体镜像），物理左转对应
 *      out_pwm(outer, inner) -> 左轮正转、右轮反转；测试按实车物理方向断言。 */
static void pass_left_turn(uint8_t expect_p, uint8_t slow_after)
{
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == expect_p);

    if (expect_p == 5u) {
        /* p5 先直行 P5_PRE_LEFT_MS，再进入和 p3/p4 一样的左转。 */
        CHECK(app_state() == ST_PRE_LEFT);
        feed(0x00u, P5_PRE_LEFT_MS - CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_PRE_LEFT);
        CHECK(pwm_l() == duty_of(SPEED_COMPLEX));
        CHECK(pwm_r() == duty_of(SPEED_COMPLEX));
        feed(0x00u, CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_TURN_LEFT);
    } else {
        CHECK(app_state() == ST_TURN_LEFT);
    }

    /* 旋转阶段：左轮正转、右轮反转（车体向左原地转）。 */
    feed(0x00u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);
    CHECK(pwm_l() == duty_of(TURN90_OUTER_PWM));
    CHECK(pwm_r() == duty_of(TURN90_INNER_PWM));
    CHECK(!stub_reversed(PWM_L_CH));
    CHECK(stub_reversed(PWM_R_CH));

    /* 转满 TURN90_MS 后进入慢速找线阶段：默认继续向原方向慢转。 */
    feed(0x00u, TURN90_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);
    CHECK(pwm_l() == duty_of(TURN_FIND_PWM));
    CHECK(pwm_r() == duty_of(TURN_FIND_INNER_PWM));
    CHECK(!stub_reversed(PWM_L_CH));
    CHECK(stub_reversed(PWM_R_CH));

    /* 中间探头压黑：找到新方向中线，按指令回普通/慢速闭环循迹，不重复计十字。 */
    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(app_state() == (slow_after ? ST_TRACK_SLOW : ST_TRACK));
    CHECK(app_cross_count() == expect_p);
    CHECK(pwm_l() == duty_of(slow_after ? SPEED_COMPLEX : SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(slow_after ? SPEED_COMPLEX : SPEED_DEBUG));

    arm_after_clear();
    CHECK(app_cross_count() == expect_p);
}

static void test_slow_closed_loop_and_exit(void)
{
    printf("complex flex: p4 -> slow closed-loop tracking -> p5 exits to normal speed\n");

    begin_track();
    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u, 0u);      /* p3 普通左转，仍为普通速度 */
    CHECK(app_state() == ST_TRACK);
    pass_left_turn(4u, 1u);      /* p4 左转后进入慢速闭环循迹 */
    CHECK(app_state() == ST_TRACK_SLOW);

    /* 慢速直行/两档闭环差速全部用 SPEED_COMPLEX_* 参数，而不是普通 SPEED_DEBUG。 */
    feed(0x00u, CONTROL_PERIOD_MS);      /* 全白按居中直行 */
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(pwm_l() == duty_of(SPEED_COMPLEX));
    CHECK(pwm_r() == duty_of(SPEED_COMPLEX));

    feed(0x03u, CONTROL_PERIOD_MS);      /* 左+中压黑：原地左转，内轮反转外轮正转 */
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(pwm_l() == duty_of(SPEED_COMPLEX_PIVOT_IN));
    CHECK(pwm_r() == duty_of(SPEED_COMPLEX_PIVOT_OUT));
    CHECK(stub_reversed(PWM_L_CH) && !stub_reversed(PWM_R_CH));

    feed(0x01u, CONTROL_PERIOD_MS);      /* 仅左压黑：内轮反转急左修 */
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(pwm_l() == duty_of(SPEED_COMPLEX_HARD_SLOW));
    CHECK(pwm_r() == duty_of(SPEED_COMPLEX_HARD_FAST));
    CHECK(stub_reversed(PWM_L_CH) && !stub_reversed(PWM_R_CH));

    feed(0x06u, CONTROL_PERIOD_MS);      /* 右+中压黑：原地右转，内轮反转外轮正转 */
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(pwm_l() == duty_of(SPEED_COMPLEX_PIVOT_OUT));
    CHECK(pwm_r() == duty_of(SPEED_COMPLEX_PIVOT_IN));
    CHECK(!stub_reversed(PWM_L_CH) && stub_reversed(PWM_R_CH));

    feed(0x04u, CONTROL_PERIOD_MS);      /* 仅右压黑：内轮反转急右修 */
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(pwm_l() == duty_of(SPEED_COMPLEX_HARD_FAST));
    CHECK(pwm_r() == duty_of(SPEED_COMPLEX_HARD_SLOW));
    CHECK(!stub_reversed(PWM_L_CH) && stub_reversed(PWM_R_CH));

    /* 慢速段里同样做十字去抖：不足 CROSS_DEBOUNCE_MS 不计 p5。 */
    feed(0x02u, CONTROL_PERIOD_MS);
    feed(0x07u, CROSS_DEBOUNCE_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK_SLOW);
    CHECK(app_cross_count() == 4u);
    feed(0x02u, CONTROL_PERIOD_MS);

    /* p5 左转：慢速段里识别十字仍查同一张路线表，左转找线后恢复普通循迹。 */
    pass_left_turn(5u, 0u);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 5u);
    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));
}

static void test_full_route(void)
{
    uint32_t start_ms = begin_track();
    uint32_t frozen;

    printf("complex flex: full complex-map route (8 crosses, 3 left turns, slow flex section, climb T-stop)\n");

    /* 去抖：只黑 6ms（< CROSS_DEBOUNCE_MS）不算十字；回白地后重新计时。 */
    feed(0x07u, CROSS_DEBOUNCE_MS - CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 0u);
    feed(0x02u, CONTROL_PERIOD_MS);
    feed(0x07u, CROSS_DEBOUNCE_MS - CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 0u);
    feed(0x02u, CONTROL_PERIOD_MS);

    pass_straight(1u);
    pass_straight(2u);
    pass_left_turn(3u, 0u);      /* 左上角：向西 -> 向南，普通速度 */
    pass_left_turn(4u, 1u);      /* 左侧第 2 个交叉：左转后进入复杂曲线慢速闭环段 */
    pass_left_turn(5u, 0u);      /* 曲线接底边：左转出复杂段，恢复普通速度 */
    pass_straight(6u);
    pass_straight(7u);

    /* p8 = ROUTE_CLIMB：进入上坡（ST_CLIMB），不再看探头，定时直行满 CLIMB_RUN_MS 停车。 */
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_cross_count() == 8u);
    CHECK(app_state() == ST_CLIMB);
    CHECK(app_fwd_laps() == 0u);
    CHECK(run_timer_is_running() == 1u);

    /* 确认 p8 当拍即开始计时；满 CLIMB_RUN_MS 前 1 拍仍直行，满时当拍停表抱闸。 */
    {
        uint32_t t_stop = millis() + CLIMB_RUN_MS;
        feed(0x02u, CLIMB_RUN_MS - CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_CLIMB);
        CHECK(app_fwd_laps() == 0u);
        CHECK(pwm_l() == duty_of(CLIMB_PWM));
        CHECK(pwm_r() == duty_of(CLIMB_PWM));
        feed(0x02u, CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_STOP);
        CHECK(app_fwd_laps() == 1u);
        CHECK(app_fault_code() == 0u);
        CHECK(stub_braked(0) && stub_braked(1));
        CHECK(run_timer_is_running() == 0u);
        frozen = run_timer_elapsed_ms(millis());
        CHECK(frozen == t_stop - start_ms);
    }

    /* 抱闸保持 BRAKE_HOLD_MS 后进入 ST_DONE，继续制动、时间冻结。 */
    feed(0x02u, BRAKE_HOLD_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_DONE);
    CHECK(stub_braked(0) && stub_braked(1));
    feed(0x02u, 300u);
    CHECK(app_state() == ST_DONE);
    CHECK(app_fwd_laps() == 1u);
    CHECK(app_cross_count() == 8u);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
    CHECK(stub_braked(0) && stub_braked(1));
}

/* 跑到 p3（左上角）并确认左转，用于测试转弯异常分支。 */
static void run_to_p3_turn(void)
{
    begin_track();
    pass_straight(1u);
    pass_straight(2u);
    feed(0x07u, CROSS_DEBOUNCE_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);
    CHECK(app_cross_count() == 3u);
}

static void test_turn_overshoot(void)
{
    printf("basic turn: overshoot detected by opposite sensor and corrected back\n");

    run_to_p3_turn();

    /* 原地旋转 + 找线阶段都没看到中线（全白）。 */
    feed(0x00u, TURN90_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);

    /* 线出现在车体物理右侧探头（本车镜像：IR_L=0x01 装在物理右侧，见 config.h TURN_MIRROR）
     * = 左转转过了 -> 改为慢速右转回正（左轮反转、右轮正转）。 */
    feed(0x01u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TURN_LEFT);
    CHECK(stub_reversed(PWM_L_CH));
    CHECK(!stub_reversed(PWM_R_CH));
    CHECK(pwm_l() == duty_of(TURN_FIND_INNER_PWM));
    CHECK(pwm_r() == duty_of(TURN_FIND_PWM));

    /* 回正后中间探头压黑 -> 回普通循迹。 */
    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_TRACK);
    CHECK(app_cross_count() == 3u);
}

static void test_turn_timeout(void)
{
    uint32_t t_frozen;

    printf("basic turn: find-line timeout -> FAULT 2, timer frozen, motor coast\n");

    run_to_p3_turn();
    CHECK(run_timer_is_running() == 1u);

    feed(0x00u, TURN90_MS + TURN_FIND_TIMEOUT_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_FAULT);
    CHECK(app_fault_code() == 2u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(stub_pwm(0) == 0 && stub_pwm(1) == 0);

    t_frozen = run_timer_elapsed_ms(millis());
    feed(0x00u, 200u);
    CHECK(run_timer_elapsed_ms(millis()) == t_frozen);
    CHECK(app_state() == ST_FAULT);
    CHECK(stub_pwm(0) == 0 && stub_pwm(1) == 0);
}

int main(void)
{
    test_full_route();
    test_slow_closed_loop_and_exit();
    test_turn_overshoot();
    test_turn_timeout();
    printf("test_basic_turn: %s (%d checks, %d failures)\n",
           s_fails ? "FAIL" : "PASS", s_checks, s_fails);
    return s_fails ? 1 : 0;
}