/**
 * @file    route.h
 * @brief   初级地图固定路线表：第 p 个十字 -> 要执行的指令。
 *
 * 路线按红箭头闭环写死（从右上 P3 坡道顶出发，沿顶部向左）：
 *   p1  直行
 *   p2  直行
 *   p3  左上角  左转
 *   p4  直行
 *   p5  直行
 *   p6  左下角  左转
 *   p7  直行
 *   p8  直行
 *   p9  直行
 *   （右下圆角弯不计数，普通循迹顺线过弯）
 *   p10 直行
 *   p11 右侧最后一个十字（坡道前）-> 上坡
 *
 * 改路线只改 route.c 的表，不改 app.c 的状态机。
 */
#ifndef ROUTE_H
#define ROUTE_H

#include <stdint.h>

/** 十字/路段指令。 */
typedef enum {
    ROUTE_STRAIGHT = 0,  /* 直行通过十字 */
    ROUTE_LEFT,          /* 原地左转 90° 后找线 */
    ROUTE_RIGHT,         /* 原地右转 90° 后找线 */
    ROUTE_CLIMB,         /* 进入最后上坡段，坡顶 T 标停车 */
    ROUTE_STOP           /* 结束（含超出表的兜底） */
} route_cmd_t;

/** 路线表里的十字总数（不含起点 T 标与坡顶终点 T 标）。 */
#define ROUTE_CROSS_TOTAL   11u

/**
 * 查第 cross_no 个十字（从 1 开始）应执行的指令。
 * cross_no 为 0 或超过 ROUTE_CROSS_TOTAL 时返回 ROUTE_STOP。
 */
route_cmd_t route_cmd(uint8_t cross_no);

#endif /* ROUTE_H */
