/**
 * @file    sim_main.c
 * @brief   用假时间和假传感器跑完整状态机，验证流程与计圈时序。
 *
 * 流程固定：正向 2 圈 -> 原地掉头 -> 逆时针 2 圈 -> 起点停。
 */
#include <stdio.h>

#include "app.h"
#include "board.h"
#include "config.h"

void stub_advance(uint32_t ms);
void stub_set_mask(uint8_t mask);
int16_t stub_pwm(uint8_t ch);
int     stub_beep(void);

static int g_fail;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            printf("  FAIL %s:%d  %s (state=%d)\n",                      \
                   __FILE__, __LINE__, #cond, (int)app_state());         \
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
    printf("流程: 正向 %d 圈 -> 掉头 -> 逆时针 %d 圈 -> 起点停\n", TARGET_FWD, TARGET_REV);

    app_init();

    /* ---- 要求1：上电自检 + 5s 倒计时，车压在十字上 ---- */
    feed(0x07u, INIT_MS);
    CHECK(app_state() == ST_ARM);
    feed(0x07u, CONTROL_PERIOD_MS);
    CHECK(stub_beep() == 1);

    feed(0x07u, START_DELAY_MS - 2u * CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_ARM);
    feed(0x07u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(stub_beep() == 0);

    feed(0x02u, 2000u);
    CHECK(stub_pwm(0) > 3000);          /* 巡航段占空比 */
    feed(0x07u, 120u);
    CHECK(app_state() == ST_RUN_FWD);

    /* ---- 正向第 2 圈 -> 掉头 ---- */
    feed(0x02u, 2000u);
    feed(0x07u, 120u);
    CHECK(app_state() == ST_UTURN);

    /* ---- 原地掉头 ---- */
    feed(0x07u, 1200u);
    CHECK(app_state() == ST_RUN_REV);

    /* ---- 反向第 1 圈 ---- */
    feed(0x02u, 2000u);
    feed(0x07u, 120u);
    CHECK(app_state() == ST_RUN_REV);

    /* ---- 反向第 2 圈 -> 停车 ---- */
    feed(0x02u, 1600u);
    CHECK(stub_pwm(0) < 3000);          /* 末圈 65% 后已降速 */
    feed(0x02u, 400u);
    feed(0x07u, 120u);
    CHECK(app_state() == ST_STOP);

    /* ---- 斜坡收油 + 短路制动 ---- */
    feed(0x02u, 500u);
    CHECK(app_state() == ST_DONE);
    CHECK(stub_pwm(0) == 0);
    CHECK(stub_pwm(1) == 0);
    CHECK(stub_beep() == 1);            /* 停稳提示音 */
    feed(0x02u, 5200u);
    CHECK(stub_beep() == 0);            /* 5s 后自动静音 */

    if (g_fail) {
        printf("SIM FAILED: %d\n", g_fail);
        return 1;
    }
    printf("SIM PASSED\n");
    return 0;
}