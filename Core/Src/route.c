/**
 * @file    route.c
 * @brief   复杂地图固定路线表实现（只读表，现场改路线只动这里）。
 */
#include "route.h"

/* 下标 = 十字序号 p - 1。 */
static const route_cmd_t s_route[ROUTE_CROSS_TOTAL] = {
    ROUTE_STRAIGHT,   /* p1 顶边第 1 个交叉 */
    ROUTE_STRAIGHT,   /* p2 顶边第 2 个交叉 */
    ROUTE_LEFT,       /* p3 左上角：向西 -> 向南 */
    ROUTE_LEFT_SLOW,  /* p4 左侧第 2 个交叉：向南 -> 向东，转后降速闭环走中央复杂曲线 */
    ROUTE_LEFT,       /* p5 中央曲线接底边：向南 -> 向东，出复杂段恢复普通速度 */
    ROUTE_STRAIGHT,   /* p6 底边交叉 */
    ROUTE_STRAIGHT,   /* p7 右边第 1 个交叉（右下圆角弯之后） */
    ROUTE_CLIMB       /* p8 坡道前最后一个交叉：上坡定时直行停车 */
};

route_cmd_t route_cmd(uint8_t cross_no)
{
    if (cross_no == 0u || cross_no > ROUTE_CROSS_TOTAL) {
        return ROUTE_STOP;
    }
    return s_route[cross_no - 1u];
}
