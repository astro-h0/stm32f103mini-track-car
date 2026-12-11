/**
 * @file    ir_sensor.h
 * @brief   三路红外（TCRT5000）接口：原始电平 -> 掩码/误差，供循迹与计圈使用。
 *
 * 掩码约定：bit0=左、bit1=中、bit2=右，1=压黑线。
 * 误差约定：线在车体左侧为正，右侧为负，范围 -100..+100。
 */
#ifndef IR_SENSOR_H
#define IR_SENSOR_H

#include <stdint.h>

/**
 * 读三路并归一化。
 * @return bit0=L, bit1=C, bit2=R，1 = 压黑线（已按 IR_ACTIVE_LOW 取反）。
 * 全 0 = 全白（丢线/起跑不在线上）、0x07 = 三路全黑（十字）。
 */
uint8_t ir_mask(void);

/** 三路全黑？1=是（十字候选，还需要 lap_counter 做时间去抖）。 */
uint8_t ir_cross(void);

/** 三路全白？1=是（丢线候选，app 里累计 LOST_MS 判故障）。 */
uint8_t ir_lost(void);

/**
 * 由掩码算循迹误差。
 * @return -100..+100；0=居中 / 十字 / 跨线间隙（0x05）均为直行；
 *         正=线在左（左转），负=线在右（右转）。
 */
int8_t  ir_error(void);

#endif /* IR_SENSOR_H */
