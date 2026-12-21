/**
 * @file    test_route.c
 * @brief   复杂地图固定路线表回归：核对 8 个十字的指令与越界兜底。
 */
#include <stdio.h>

#include "route.h"

static int s_fails;

static void expect_cmd(uint8_t p, route_cmd_t want)
{
    route_cmd_t got = route_cmd(p);
    if (got != want) {
        printf("  FAIL p=%u got=%d want=%d\n", (unsigned)p, (int)got, (int)want);
        s_fails++;
    }
}

int main(void)
{
    printf("route: complex map table p1..p8\n");

    expect_cmd(0u, ROUTE_STOP);
    expect_cmd(1u, ROUTE_STRAIGHT);
    expect_cmd(2u, ROUTE_STRAIGHT);
    expect_cmd(3u, ROUTE_LEFT);       /* 左上角 */
    expect_cmd(4u, ROUTE_LEFT_SLOW);  /* 左侧第 2 个交叉：左转进中央复杂曲线并降速 */
    expect_cmd(5u, ROUTE_LEFT);       /* 曲线接底边：左转回普通速度 */
    expect_cmd(6u, ROUTE_STRAIGHT);
    expect_cmd(7u, ROUTE_STRAIGHT);
    expect_cmd(8u, ROUTE_CLIMB);      /* 坡道前 */
    expect_cmd(9u, ROUTE_STOP);       /* 越界 */
    expect_cmd(255u, ROUTE_STOP);

    if (s_fails) {
        printf("ROUTE TEST FAILED: %d\n", s_fails);
        return 1;
    }
    printf("ROUTE TEST PASSED\n");
    return 0;
}