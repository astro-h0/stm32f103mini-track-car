/**
 * @file    test_lost_line.c
 * @brief   丢线策略回归：三路全白时保持直行，只有长时间丢线才报故障 2。
 *
 * 覆盖：
 *   1) 压着起点的十字（三路全黑）起步，不报故障；
 *   2) 起跑后立刻离开线（全白）一段时间 -> 仍直行（两轮 PWM 相等且 > 0），不报故障；
 *   3) 短暂丢线后找回中线 -> 继续循迹，不报故障；
 *   4) 连续丢线超过 LOST_FWD_MS -> 报故障 2（真正脱轨才停）。
 */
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
            printf("  FAIL %s:%d  %s (state=%d fault=%d)\n",             \
                   __FILE__, __LINE__, #cond,                            \
                   (int)app_state(), (int)app_fault_code());             \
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

int main(void)
{
    printf("丢线策略: 全白直行, 连续 %u ms 才报故障 2\n", (unsigned)LOST_FWD_MS);

    /* ---- 1) 压在起点十字上起步 ---- */
    app_init();
    feed(0x07u, 800u);
    CHECK(app_state() == ST_ARM);
    feed(0x07u, 5200u);
    CHECK(app_state() == ST_RUN_FWD);

    /* ---- 2) 离开线，全白 1s：应继续直行，不报故障 ---- */
    feed(0x00u, 1000u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fault_code() == 0);
    CHECK(stub_pwm(0) > (int16_t)((int32_t)SPEED_CRUISE * PWM_ARR / 1000 / 2));
    CHECK(stub_pwm(0) == stub_pwm(1));   /* 误差按 0 处理 -> 两轮相等 */

    /* ---- 3) 找回中线：继续循迹 ---- */
    feed(0x02u, 500u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fault_code() == 0);

    /* ---- 4) 连续全白超过 LOST_FWD_MS：报故障 2 ----
     * 注意 s_lost_ms 在 500 处饱和（step() 里封顶），所以故障是在累计到 500
     * 之后的那一周期触发的；这里只喂 LOST_FWD_MS + 1 个周期即可看到结果。 */
    feed(0x00u, LOST_FWD_MS + 10u);
    CHECK(app_state() == ST_FAULT);
    CHECK(app_fault_code() == 2);
    CHECK(stub_pwm(0) == 0);             /* 故障后电机断电 */

    /* ---- 5) 全黑（十字）起步也不该报故障，能正常直行 ---- */
    app_init();
    feed(0x07u, 800u);
    feed(0x07u, 5200u);
    CHECK(app_state() == ST_RUN_FWD);
    feed(0x07u, 300u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(stub_pwm(0) > (int16_t)((int32_t)SPEED_CRUISE * PWM_ARR / 1000 / 2));

    if (g_fail) {
        printf("LOST LINE TEST FAILED: %d\n", g_fail);
        return 1;
    }
    printf("LOST LINE TEST PASSED\n");
    return 0;
}