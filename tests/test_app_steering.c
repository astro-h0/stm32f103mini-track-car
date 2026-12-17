#include <stdio.h>

#include "app.h"
#include "board.h"
#include "config.h"

void stub_advance(uint32_t ms);
void stub_set_mask(uint8_t mask);
int16_t stub_pwm(uint8_t ch);

static int g_fail;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            printf("  FAIL %s:%d  %s (L=%d R=%d)\n",                    \
                   __FILE__, __LINE__, #cond,                           \
                   (int)stub_pwm(0), (int)stub_pwm(1));                 \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

static void feed(uint8_t mask, uint32_t ms)
{
    uint32_t elapsed;

    stub_set_mask(mask);
    for (elapsed = 0; elapsed < ms; elapsed += CONTROL_PERIOD_MS) {
        stub_advance(CONTROL_PERIOD_MS);
        app_tick();
    }
}

static int pwm_for_speed(int speed)
{
    return (int)((int32_t)speed * PWM_ARR / 1000);
}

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
    app_init();
    feed(0x07u, INIT_MS);
    CHECK(app_state() == ST_ARM);
    feed(0x07u, START_DELAY_MS);
    CHECK(app_state() == ST_RUN_FWD);

    feed(0x02u, 1000u);
    CHECK(stub_pwm(0) == pwm_for_speed(SPEED_CRUISE));
    CHECK(stub_pwm(1) == pwm_for_speed(SPEED_CRUISE));

    feed(0x03u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == pwm_for_speed(SPEED_CRUISE - APP_STEER_DELTA));
    CHECK(pwm_r() == pwm_for_speed(SPEED_CRUISE + APP_STEER_DELTA));

    feed(0x06u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == pwm_for_speed(SPEED_CRUISE + APP_STEER_DELTA));
    CHECK(pwm_r() == pwm_for_speed(SPEED_CRUISE - APP_STEER_DELTA));

    /* 0x05（左右黑、中间白）也是“居中”：以前掉进 PD 分支按 err=+100 满舵左转，
     * 车会“看到中间就一直往左甩”，必须两轮同速。 */
    feed(0x05u, CONTROL_PERIOD_MS);
    CHECK(stub_pwm(0) == pwm_for_speed(SPEED_CRUISE));
    CHECK(stub_pwm(1) == pwm_for_speed(SPEED_CRUISE));

    feed(0x01u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == pwm_for_speed(SPEED_CRUISE - APP_STEER_FAST_DELTA));
    CHECK(pwm_r() == PWM_ARR);

    feed(0x04u, CONTROL_PERIOD_MS);
    CHECK(pwm_l() == PWM_ARR);
    CHECK(pwm_r() == pwm_for_speed(SPEED_CRUISE - APP_STEER_FAST_DELTA));

    feed(0x00u, CONTROL_PERIOD_MS);
    CHECK(stub_pwm(0) == stub_pwm(1));

    if (g_fail) {
        printf("APP STEERING TEST FAILED: %d\n", g_fail);
        return 1;
    }
    printf("APP STEERING TEST PASSED\n");
    return 0;
}
