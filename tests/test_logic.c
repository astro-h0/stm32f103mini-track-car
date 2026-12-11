/**
 * @file    test_logic.c
 * @brief   纯逻辑单测：十字检测与 PD 方向。PC 上运行，不碰硬件。
 */
#include <stdio.h>

#include "config.h"
#include "lap_counter.h"
#include "line_follow.h"

static int g_fail;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

static void test_cross_boot_on_cross(void)
{
    cross_t  c;
    uint32_t t;

    printf("[cross] 上电压在十字上，不应计圈\n");
    cross_init(&c);
    CHECK(cross_update(&c, 1, 0) == 0);
    CHECK(cross_update(&c, 1, 5) == 0);
    CHECK(cross_update(&c, 1, 100) == 0);
    CHECK(c.armed == 0);

    printf("[cross] 离开全黑 150ms 后武装（压回车道线也算离开）\n");
    for (t = 105; t <= 300; t += 5) {
        CHECK(cross_update(&c, 0, t) == 0);
    }
    CHECK(c.armed == 1);

    printf("[cross] 检测到全黑立即计一圈（无时间门槛），且只计一次\n");
    CHECK(cross_update(&c, 1, 305) == 1);   /* 第一拍读到全黑就报 */
    CHECK(cross_update(&c, 1, 310) == 0);
    CHECK(cross_update(&c, 1, 500) == 0);
    CHECK(c.armed == 0);
}

static void test_cross_disarm(void)
{
    cross_t c;

    printf("[cross] disarm 后压线也不报\n");
    cross_init(&c);
    cross_disarm(&c);
    CHECK(cross_update(&c, 1, 0) == 0);
    CHECK(cross_update(&c, 1, 50) == 0);
}

static void test_cross_short_glitch(void)
{
    cross_t c;

    printf("[cross] 现在单拍全黑也计一圈（按需求取消时间门槛）\n");
    cross_init(&c);
    cross_update(&c, 0, 0);
    cross_update(&c, 0, 160);       /* 武装 */
    CHECK(cross_update(&c, 1, 200) == 1);   /* 只黑一拍也认 */

    printf("[cross] 计完后压着不放不重复计，离开 150ms 后可再计\n");
    CHECK(cross_update(&c, 1, 205) == 0);   /* 还压着：去抖，不重复 */
    for (uint32_t t = 210; t <= 400; t += 5) {
        cross_update(&c, 0, t);             /* 离开全黑，重新武装 */
    }
    CHECK(c.armed == 1);
    CHECK(cross_update(&c, 1, 405) == 1);
}

static void test_pd(void)
{
    printf("[pd] 线在左 -> 正转向\n");
    lf_reset();
    CHECK(lf_step(50) > 0);

    printf("[pd] 线在右 -> 负转向\n");
    lf_reset();
    CHECK(lf_step(-50) < 0);

    printf("[pd] 居中 -> 0\n");
    lf_reset();
    CHECK(lf_step(0) == 0);

    printf("[pd] 转向限幅\n");
    lf_reset();
    CHECK(lf_step(100) <= LF_TURN_LIMIT);
    lf_reset();
    CHECK(lf_step(-100) >= -LF_TURN_LIMIT);
}

int main(void)
{
    test_cross_boot_on_cross();
    test_cross_disarm();
    test_cross_short_glitch();
    test_pd();

    if (g_fail) {
        printf("FAILED: %d\n", g_fail);
        return 1;
    }
    printf("ALL LOGIC TESTS PASSED\n");
    return 0;
}