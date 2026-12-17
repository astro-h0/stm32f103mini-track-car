/**
 * @file    app.h
 * @brief   单圈计时循迹状态机接口。
 *
 * 流程：上电自检 -> ST_ARM 等 K1 启动键 -> ST_RUN_FWD 循迹并计时 ->
 *       返回起点十字（三路全黑）立即 ST_STOP 刹停并停表 -> ST_DONE 保持制动。
 * 调用关系：main -> board_init() -> app_init() -> 循环 app_tick()。
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>

/** 运行状态（同时用于串口 st= 字段）。 */
typedef enum {
    ST_INIT = 0,   /* 上电自检（INIT_MS 内等采样稳定、查电池） */
    ST_ARM,        /* 停在起点，等 K1（PA0）按下后起步并同时计时 */
    ST_RUN_FWD,    /* 循迹中，检测返回起点十字 */
    ST_STOP,       /* 检测到起点十字：立即抱闸、停表，保持 BRAKE_HOLD_MS */
    ST_DONE,       /* 已停稳：保持制动，OLED 显示冻结时间 */
    ST_FAULT       /* 故障：滑行，LED 按故障码闪烁（1=低压） */
} app_state_t;

/** 业务初始化：复位所有状态与计数器，上电后调用一次。 */
void         app_init(void);

/** 控制调度入口：主循环反复调用；内部按 CONTROL_PERIOD_MS 对齐，不阻塞。 */
void         app_tick(void);

/** 当前状态（调试/显示用）。 */
app_state_t  app_state(void);

/** 当前故障码：0=无故障，1=低压。 */
uint8_t      app_fault_code(void);

/** 已完成圈数（到达起点十字后为 1）。 */
uint8_t      app_fwd_laps(void);

#endif /* APP_H */
