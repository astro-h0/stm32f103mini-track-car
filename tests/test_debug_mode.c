/**
 * @file    test_debug_mode.c
 * @brief   调试模式（DEBUG_FULL_SPEED=1）回归：上电即跑、左右双探头转向、
 *          十字计圈、2 圈掉头、丢线不停车。
 *
 * 覆盖：
 *   1) 上电 INIT 自检：蜂鸣器常响（上电提示音）、电机不转（PWM=0）；
 *   2) INIT_MS 到点后不按任何键自动进入 ST_RUN_FWD，蜂鸣器停，两轮 = SPEED_DEBUG；
 *   3) 转向只看左右探头：左黑（0x01/0x03）左转、右黑（0x04/0x06）右转，
 *      中间探头状态不影响；全白/居中/左右同时黑（0x05）/十字（0x07）一律直行；
 *   4) 十字（111）停留 >= CROSS_BLACK_MS：计一圈；压着同一条十字不重复计；
 *      离开全黑（压回中线 m=2 即可，不必全白）持续 CROSS_REARM_MS 后才能计下一次；
 *   5) 计满 DEBUG_UTURN_LAPS 圈：进 ST_UTURN 刹停原地掉头，掉头完成进 ST_RUN_REV，
 *      之后继续循迹且不再计圈；
 *   6) 全白 3 秒：继续直行，不报故障 2。
 */
#include <stdio.h>

#include "app.h"
#include "board.h"
#include "config.h"

void stub_advance(uint32_t ms);
void stub_set_mask(uint8_t mask);
void stub_set_key(int pressed);
int16_t stub_pwm(uint8_t ch);
int     stub_beep(void);
int     stub_reversed(uint8_t ch);

static int g_fail;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            printf("  FAIL %s:%d  %s (state=%d pwm=%d/%d laps=%u fault=%d)\n", \
                   __FILE__, __LINE__, #cond,                            \
                   (int)app_state(), (int)stub_pwm(0), (int)stub_pwm(1), \
                   (unsigned)app_fwd_laps(), (int)app_fault_code());     \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

static void feed(uint8_t mask, uint32_t ms)
{
    uint32_t t;

    stub_set_mask(mask);
    for (t = 0; t < ms; t += CONTROL_PERIOD_MS) {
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

static int straight(void)
{
    return duty_of(SPEED_DEBUG);
}

/* 物理左右轮对应的电机通道：MOTOR_LR_SWAP=1 时通道接反，由 motor_set 交换输出 */
#if MOTOR_LR_SWAP
#define PWM_L_CH 1u
#define PWM_R_CH 0u
#else
#define PWM_L_CH 0u
#define PWM_R_CH 1u
#endif

static int pwm_l(void)
{
    return (int)stub_pwm(PWM_L_CH);
}

static int pwm_r(void)
{
    return (int)stub_pwm(PWM_R_CH);
}

int main(void)
{
    printf("调试模式: 上电即跑, 基础速度 %u(千分比), 左黑左转/右黑右转, 2 圈掉头\n",
           (unsigned)SPEED_DEBUG);

    /* ---- 1) 上电自检：蜂鸣器响、电机不转 ---- */
    stub_set_key(0);
    app_init();
    feed(0x00u, INIT_MS / 2u);
    CHECK(app_state() == ST_INIT);
    CHECK(stub_beep() == 1);                 /* 上电提示音 */
    CHECK(stub_pwm(0) == 0);
    CHECK(stub_pwm(1) == 0);

    /* ---- 2) 自检到点：不用按键，直接起跑 ---- */
    feed(0x00u, INIT_MS / 2u + 50u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(stub_beep() == 0);                 /* 起跑关提示音 */
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());
    CHECK(app_fwd_laps() == 0);              /* 开局圈数为 0 */

    /* ---- 3a) 直行组：居中 / 全白 / 左右同时黑 / 十字，一律两轮同速 ---- */
    feed(0x02u, CONTROL_PERIOD_MS);
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    feed(0x05u, CONTROL_PERIOD_MS);           /* 左右黑、中间白：方向不明 -> 直行 */
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    feed(0x00u, CONTROL_PERIOD_MS);           /* 全白：直行找线 */
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    /* ---- 3b) 左黑就左转：两路压线内轮滑行，只剩外侧内轮反转急转 ---- */
    feed(0x03u, CONTROL_PERIOD_MS);           /* 左 + 中压黑：外轮满速、内轮滑行 */
    CHECK(pwm_l() == duty_of(SPEED_DEBUG_SLOW));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG_FAST));

    feed(0x01u, CONTROL_PERIOD_MS);           /* 只剩左探头：左轮反转急左转 */
    CHECK(pwm_l() == duty_of(SPEED_DEBUG_HARD_SLOW));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG_HARD_FAST));
#if SPEED_DEBUG_HARD_SLOW < 0
    CHECK(stub_reversed(PWM_L_CH));
#endif

    /* ---- 3c) 右黑就右转 ---- */
    feed(0x06u, CONTROL_PERIOD_MS);           /* 中 + 右压黑：外轮满速、内轮滑行 */
    CHECK(pwm_l() == duty_of(SPEED_DEBUG_FAST));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG_SLOW));

    feed(0x04u, CONTROL_PERIOD_MS);           /* 只剩右探头：右轮反转急右转 */
    CHECK(pwm_l() == duty_of(SPEED_DEBUG_HARD_FAST));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG_HARD_SLOW));
#if SPEED_DEBUG_HARD_SLOW < 0
    CHECK(stub_reversed(PWM_R_CH));
#endif

    /* ---- 3d) 丢线（全白）：按居中直行找线，不原地打转 ---- */
    feed(0x00u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == duty_of(SPEED_DEBUG));
    CHECK(pwm_r() == duty_of(SPEED_DEBUG));

    /* ---- 4) 十字：直行 + 计圈（全黑 >= CROSS_BLACK_MS 才计一次） ---- */
    feed(0x02u, 400u);                        /* 压回中线，足够重新武装 */
    CHECK(app_fwd_laps() == 0);
    feed(0x07u, 40u);                         /* 压上十字，停留 40ms */
    CHECK(app_fwd_laps() == 1);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    feed(0x07u, 300u);                        /* 一直压着同一条十字：不重复计数 */
    CHECK(app_fwd_laps() == 1);

#if DEBUG_UTURN_ENABLE
    /* ---- 5) 第 2 圈：计满就刹停原地掉头 ---- */
    feed(0x02u, 400u);                        /* 离开十字，重新武装 */
    feed(0x07u, 40u);
    CHECK(app_fwd_laps() == (unsigned)DEBUG_UTURN_LAPS);
    CHECK(app_state() == ST_UTURN);           /* 立刻进入掉头，不再继续跑 */

    /* 掉头：TURN_SETTLE_MS 刹停 + DEBUG_TURN_MS 原地转，留足余量 */
    feed(0x02u, TURN_SETTLE_MS + DEBUG_TURN_MS + 200u);
    CHECK(app_state() == ST_RUN_REV);         /* 掉头完成，进入反向循迹 */
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    /* 反向段继续循迹，但不再计圈、不再掉头 */
    feed(0x02u, 400u);
    feed(0x07u, 40u);
    CHECK(app_fwd_laps() == (unsigned)DEBUG_UTURN_LAPS);
    CHECK(app_state() == ST_RUN_REV);

    /* ---- 6) 丢线 3 秒：不停车、不报故障 ---- */
    feed(0x00u, 3000u);
    CHECK(app_state() == ST_RUN_REV);
    CHECK(app_fault_code() == 0);
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());
#else
    /* ---- 5) 只循迹：计到第 2 圈也不掉头，继续跑 ---- */
    feed(0x02u, 400u);
    feed(0x07u, 40u);
    CHECK(app_fwd_laps() == 2);
    CHECK(app_state() == ST_RUN_FWD);         /* 关键：不进入掉头 */
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());

    /* 第 3 圈、再多跑几圈也照样循迹，绝不掉头 */
    feed(0x02u, 400u);
    feed(0x07u, 40u);
    CHECK(app_fwd_laps() == 3);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(stub_pwm(0) == straight());

    /* ---- 6) 丢线 3 秒：不停车、不报故障 ---- */
    feed(0x00u, 3000u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fault_code() == 0);
    CHECK(stub_pwm(0) == straight());
    CHECK(stub_pwm(1) == straight());
#endif

    /* ---- 7) 按键不再有任何作用：按住 1s 也照跑 ---- */
    stub_set_key(1);
    feed(0x02u, 1000u);
    stub_set_key(0);
    CHECK(stub_pwm(0) == straight());

    if (g_fail) {
        printf("DEBUG MODE TEST FAILED: %d\n", g_fail);
        return 1;
    }
    printf("DEBUG MODE TEST PASSED\n");
    return 0;
}
