/**
 * @file    telemetry.h
 * @brief   串口遥测模块：按固定周期通过 USART1(PA9/PA10) 上报运行数据。
 *
 * 本模块只负责“组装一帧 + 限频发送”，不参与任何控制决策；
 * 数据来源由 app.c 传入，发送周期见 config.h 的 TELEMETRY_PERIOD_MS。
 * 输出为一行文本（115200-8-N-1），便于串口助手观察：
 *   st=3 m=2 e=0 l=580 r=620 f=1 r=0 v=11980 c=0
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

/** 一次上报的字段集合（单位与 app/ir_sensor 一致）。 */
typedef struct {
    uint32_t state;     /**< 状态机状态 app_state_t（0..7） */
    uint32_t mask;      /**< 三路红外位图，bit0=最左 */
    int32_t  err;       /**< 循迹偏差 -100..+100 */
    int32_t  pwm_l;     /**< 左轮 PWM，负=反转（-1000..+1000） */
    int32_t  pwm_r;     /**< 右轮 PWM，负=反转 */
    uint32_t fwd_cnt;   /**< 已完成的正向圈数 */
    uint32_t rev_cnt;   /**< 已完成的反向圈数 */
    uint16_t battery_mv; /**< 电池电压，单位 mV */
    uint32_t fault;     /**< 故障码，0=正常（app_fault_code()） */
} telemetry_frame_t;

/** 初始化：记录节拍起点，之后 telemetry_task 按周期发送。 */
void telemetry_init(uint32_t now_ms);

/**
 * 周期任务：内部限频，到点才发一行；调用方每 5ms 调一次即可，不会阻塞。
 * @param now_ms 当前毫秒数
 * @param f      本帧数据（调用方栈上即可）
 */
void telemetry_task(uint32_t now_ms, const telemetry_frame_t *f);

#endif /* TELEMETRY_H */
