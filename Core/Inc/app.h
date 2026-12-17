/**
 * @file    app.h
 * @brief   业务状态机接口：把“延时起步、计圈、掉头、停车、故障”组织成固定流程。
 *
 * 调用关系：main -> board_init() -> app_init() -> 循环 app_tick()。
 * app_tick 内部按 CONTROL_PERIOD_MS(2ms) 调度，非阻塞；状态流转全部在本模块，
 * 硬件细节交给 motor / ir_sensor / line_follow / lap_counter / telemetry / board。
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>

/** 运行状态（同时用于串口 st= 字段，顺序不要改，改了会破坏已有日志对照）。 */
typedef enum {
    ST_INIT = 0,   /* 上电自检（INIT_MS 内等采样稳定、查电池） */
    ST_ARM,        /* 要求1：停在十字上延时 START_DELAY_MS，LED 闪 */
    ST_RUN_FWD,    /* 正向循迹：TARGET_FWD 圈，末圈提前降速 */
    ST_UTURN,      /* 要求3：原地掉头（开环定时） */
    ST_RUN_REV,    /* 反向循迹：TARGET_REV 圈，末圈提前降速 */
    ST_STOP,       /* One-lap mode brakes immediately and holds until DONE. */
    ST_DONE,       /* One-lap mode keeps braking with the elapsed time frozen. */
    ST_FAULT       /* 故障：滑行，LED 按故障码闪，1 低压/2 丢线/3 超时/4 掉头超时 */
} app_state_t;

/** 业务初始化：复位所有状态与计数器，上电后调用一次。 */
void         app_init(void);

/** 5ms 调度入口：主循环反复调用；内部自己对齐节拍，不阻塞。 */
void         app_tick(void);

/** 当前状态（调试/按键控制时可读）。 */
app_state_t  app_state(void);

/** 当前故障码：0=无故障，1 低压，2 丢线，3 单圈超时，4 掉头超时。 */
uint8_t      app_fault_code(void);

/** 已计圈数（调试模式也计数，串口 f= 字段同源）。 */
uint8_t      app_fwd_laps(void);

#endif /* APP_H */
