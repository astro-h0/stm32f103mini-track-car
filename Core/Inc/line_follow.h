/**
 * @file    line_follow.h
 * @brief   循迹转向控制器接口（Q8 定点 PD，纯逻辑，不依赖硬件）。
 *
 * 上层用法：turn = lf_step(err); left = base - turn; right = base + turn。
 * turn>0 表示线在左侧，需要左转（左轮减速、右轮加速）。
 */
#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

/** 清掉微分历史：起步、掉头后调用，避免用上一段的误差做微分。 */
void    lf_reset(void);

/**
 * 一步 PD 计算。
 * @param err 当前误差 -100..+100（来自 ir_error）
 * @return    转向量，单位与 PWM 相同（约 ±LF_TURN_LIMIT），正=左转
 */
int16_t lf_step(int8_t err);

#endif /* LINE_FOLLOW_H */
