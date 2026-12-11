/**
 * @file    ir_sensor.c
 * @brief   三路红外归一化与误差计算（TCRT5000，数字量 DO 输出）。
 *
 * 约定：
 *   mask   bit0=L bit1=C bit2=R，1 = 压黑线（已按 IR_ACTIVE_LOW 处理）；
 *   error  线在车体左侧为正、右侧为负，范围 -100..+100；
 *   十字（三路全黑）误差按 0 处理，让车直行通过，具体计数由 lap_counter 负责。
 */
#include "ir_sensor.h"
#include "board.h"
#include "config.h"

/** 读三路并归一化成“压黑线=1”的位图；IR_ACTIVE_LOW 决定是否取反。 */
uint8_t ir_mask(void)
{
    uint8_t m = 0;
    uint8_t i;

    for (i = 0; i < IR_NUM; i++) {
        int v = bsp_ir_read(i);     /* 0/1 原始电平 */
#if IR_ACTIVE_LOW
        v = !v;                     /* 模块 DO 压黑线输出低电平 -> 取反后 1 表示黑线 */
#endif
        if (v) {
            m |= (uint8_t)(1u << i);
        }
    }
    return m;
}

/** 三路全黑 = 压上十字胶带；注意只是“候选”，时间去抖在 lap_counter.c。 */
uint8_t ir_cross(void)
{
    return ((ir_mask() & IR_CROSS_MASK) == IR_CROSS_MASK) ? 1u : 0u;
}

/** 三路全白 = 线丢了（或起跑时没压在线上），由 app 累计时间判故障。 */
uint8_t ir_lost(void)
{
    return (ir_mask() == 0u) ? 1u : 0u;
}

/**
 * 误差表（-100..+100）：
 *   左偏较多  L=1 C=0 R=0  -> +100
 *   左偏一点  L=1 C=1 R=0  -> +60
 *   居中      L=0 C=1 R=0  -> 0
 *   跨线间隙  L=1 C=0 R=1  -> 0（左右探头压线、中间压白：按直行处理）
 *   右偏一点  L=0 C=1 R=1  -> -60
 *   右偏较多  L=0 C=0 R=1  -> -100
 *   十字      L=C=R=1      -> 0（直行通过）
 *   全白      L=C=R=0      -> 0（配合 app 的丢线计时）
 */
int8_t ir_error(void)
{
    uint8_t m = ir_mask();
    uint8_t l = (m & (1u << IR_L)) ? 1u : 0u;
    uint8_t c = (m & (1u << IR_C)) ? 1u : 0u;
    uint8_t r = (m & (1u << IR_R)) ? 1u : 0u;

    if (l && c && r) {
        return 0;                   /* 十字：三路全黑，直行通过 */
    }

    if (l && r) {
        return 0;                   /* 0x05：左右黑、中间白 = 居中/跨线间隙，直行。
                                     * 必须放在 if(l) 之前，否则会被当成“只剩左探头”
                                     * 返回 +100，车看到中间就满舵左转（老 bug）。 */
    }

    if (c) {
        if (l) { return +60; }      /* 线偏到左侧两只探头下 */
        if (r) { return -60; }
        return 0;                   /* 居中 */
    }

    if (l) { return +100; }         /* 只剩左探头，偏得较多 */
    if (r) { return -100; }

    return 0;                       /* 全白：丢线，由上层判超时 */
}
