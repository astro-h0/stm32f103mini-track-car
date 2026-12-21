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
    ST_INIT = 0,      /* 上电自检（INIT_MS 内等采样稳定、查电池） */
    ST_ARM,           /* 停在 P3 坡道顶，等 K1（PA0）按下后起步并同时计时 */
    ST_DOWNHILL,      /* 低速下坡：离开起点 T 标并稳定非全黑后转普通循迹 */
    ST_TRACK,         /* 普通循迹中，检测并统计十字 */
    ST_TRACK_SLOW,    /* 复杂曲线低速闭环循迹中，同样检测并统计十字 */
    ST_GO_STRAIGHT,   /* 十字处直行通过：固定同速保持 STRAIGHT_HOLD_MS */
    ST_PRE_LEFT,      /* p5 确认后：先直行 P5_PRE_LEFT_MS，再进入左转 90° */
    ST_TURN_LEFT,     /* 十字处原地左转 90° + 慢速找线 */
    ST_TURN_RIGHT,    /* 十字处原地右转 90° + 慢速找线 */
    ST_CLIMB,         /* 上坡：忽略探头定时直行，满 CLIMB_RUN_MS 后停车 */
    ST_STOP,          /* 停车：立即抱闸、停表，保持 BRAKE_HOLD_MS */
    ST_DONE,          /* 已停稳：保持制动（或坡道驻车 PWM），OLED 显示冻结时间 */
    ST_FAULT          /* 故障：滑行，LED 按故障码闪烁（1=低压，2=转弯找不到线） */
} app_state_t;

/** 业务初始化：复位所有状态与计数器，上电后调用一次。 */
void         app_init(void);

/** 控制调度入口：主循环反复调用；内部按 CONTROL_PERIOD_MS 对齐，不阻塞。 */
void         app_tick(void);

/** 当前状态（调试/显示用）。 */
app_state_t  app_state(void);

/** 当前故障码：0=无故障，1=低压，2=转弯找线超时。 */
uint8_t      app_fault_code(void);

/** 已完成圈数（到达终点停车后为 1；OLED 分支尚无终点，恒为 0）。 */
uint8_t      app_fwd_laps(void);

/** 已确认经过的十字次数（0..ROUTE_CROSS_TOTAL）。 */
uint8_t      app_cross_count(void);

#endif /* APP_H */
