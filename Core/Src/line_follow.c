/**
 * @file    line_follow.c
 * @brief   增量式 PD（Q8 定点），输入误差、输出转向量。
 *
 * 公式：turn = (Kp*err + Kd*d_err) >> 8
 *   Kp/Kd 在 config.h 里是 Q8 定点（值/256 才是真实增益）；
 *   d_err 先限幅到 ±LF_D_LIMIT，抑制 5ms 采样噪声；
 *   turn 再限幅到 ±LF_TURN_LIMIT，防止把一侧轮子压到反转。
 * 上层：left = base - turn，right = base + turn；turn>0 左转。
 */
#include "line_follow.h"
#include "config.h"

static int16_t s_prev;      /* 上一次误差，用于差分（掉头/起步时需 lf_reset） */

void lf_reset(void)
{
    s_prev = 0;
}

/** 计算一步 PD。err 为 -100..+100，返回转向量（PWM 量级）。 */
int16_t lf_step(int8_t err)
{
    int16_t d = (int16_t)err - s_prev;      /* 误差变化量 */
    int32_t turn;

    /* 微分项限幅：单帧误差大幅跳变（过弯/压白）时不要放大冲击 */
    if (d >  LF_D_LIMIT) { d =  LF_D_LIMIT; }
    if (d < -LF_D_LIMIT) { d = -LF_D_LIMIT; }

    s_prev = err;

    /* Q8 定点乘加；>>8 即除以 256，右移对正负数均为算术右移（ARM/GCC 一致） */
    turn = ((int32_t)LF_KP * err + (int32_t)LF_KD * d) >> 8;

    /* 限幅：转向量不能超过 LF_TURN_LIMIT，否则一侧 PWM 会变负（倒转） */
    if (turn >  LF_TURN_LIMIT) { turn =  LF_TURN_LIMIT; }
    if (turn < -LF_TURN_LIMIT) { turn = -LF_TURN_LIMIT; }

    return (int16_t)turn;
}
