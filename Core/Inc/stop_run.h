/**
 * @file    stop_run.h
 * @brief   十字停车：检测到全黑十字后，把车速按斜坡降到 0 并保持，直到“停稳”。
 *
 * 题目二评分表“停止距离”：停止后位姿不超过起始位 5cm 得 5~10 分，
 * 超过 5cm 只有 1~5 分。本模块只负责“从触发到停稳”的速度曲线；
 * 最终停点由 STOP_RAMP_MS / STOP_HOLD_MS 与触发瞬间车速一起上板标定。
 *
 * 纯逻辑、无 MCU 头文件，PC 端可测：时间由调用方传入，速度用千分比表示
 * （1000 = 满速，与 app.c / motor.c 的约定一致）。
 *
 * 典型用法（app.c，B3 负责接线）：
 *   stop_run_reset();                          // 上电
 *   ...
 *   stop_run_start(now, peak_permille);        // 收到首个 EV_CROSS 的那一拍
 *   uint16_t sp = stop_run_tick(now);          // 之后每 5ms 调一次
 *   out_pwm(sp, sp);                           // 目标速度直接下发
 *   if (stop_run_is_done()) { ... }            // 已停稳：run_timer_stop(now) 并切 ST_DONE
 */
#ifndef STOP_RUN_H
#define STOP_RUN_H

#include <stdint.h>

/* ---------- 调参区（只影响停车手感，上板标定时改这里） ---------- */
#ifndef STOP_RAMP_MS
#define STOP_RAMP_MS   120u   /* 从触发瞬间车速线性降到 0 的时间（ms） */
#endif
#ifndef STOP_HOLD_MS
#define STOP_HOLD_MS   200u   /* 到 0 后再保持“静止”多久才判停稳（ms） */
#endif

/**
 * 复位：回到未触发状态（上电、重新开始前调用）。幂等。
 */
void stop_run_reset(void);

/**
 * 触发刹车。
 * @param now_ms        当前毫秒时基
 * @param peak_permille 触发瞬间的目标车速（千分比 0..1000），作为斜坡起点
 * @note 重复调用不重开（以第一次触发为准），避免十字抖动导致反复刹车。
 */
void stop_run_start(uint32_t now_ms, uint16_t peak_permille);

/**
 * 每拍调用，输出本拍的目标车速（左右轮同值，千分比）。
 * 未触发时返回 0。
 * @param now_ms 当前毫秒时基
 * @return 0..peak_permille；斜坡结束且保持期满后恒为 0
 */
uint16_t stop_run_tick(uint32_t now_ms);

/**
 * 是否已停稳：start 后满 STOP_RAMP_MS + STOP_HOLD_MS 返回 1。
 * 结果在最近一次 stop_run_tick() 时计算，未触发过时恒为 0。
 */
uint8_t stop_run_is_done(void);

/** 最近一次触发时的车速（千分比），未触发过返回 0。用于 trace/调参。 */
uint16_t stop_run_peak_speed(void);

#endif /* STOP_RUN_H */