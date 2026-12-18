/**
 * @file    route.c
 * @brief   初级地图固定路线表实现（只读表，现场改路线只动这里）。
 */
#include "route.h"

/* 下标 = 十字序号 p - 1。 */
static const route_cmd_t s_route[ROUTE_CROSS_TOTAL] = {
    ROUTE_STRAIGHT,  /* p1  顶边第 1 个交叉 */
    ROUTE_STRAIGHT,  /* p2  顶边第 2 个交叉 */
    ROUTE_LEFT,      /* p3  左上角丁字口：向西 -> 向南 */
    ROUTE_STRAIGHT,  /* p4  左边第 1 个交叉 */
    ROUTE_STRAIGHT,  /* p5  左边第 2 个交叉 */
    ROUTE_LEFT,      /* p6  左下角丁字口：向南 -> 向东 */
    ROUTE_STRAIGHT,  /* p7  底边第 1 个交叉 */
    ROUTE_STRAIGHT,  /* p8  底边第 2 个交叉 */
    ROUTE_STRAIGHT,  /* p9  底边第 3 个交叉 */
    ROUTE_STRAIGHT,  /* p10 右边第 1 个交叉（过了右下圆角弯之后） */
    ROUTE_CLIMB      /* p11 右边最后一个交叉（坡道前）：上坡 */
};

route_cmd_t route_cmd(uint8_t cross_no)
{
    if (cross_no == 0u || cross_no > ROUTE_CROSS_TOTAL) {
        return ROUTE_STOP;
    }
    return s_route[cross_no - 1u];
}
