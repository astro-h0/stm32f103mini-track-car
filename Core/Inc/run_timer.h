/**
 * @file    run_timer.h
 * @brief   单次运行计时器（题目二：启动即计时，停稳即停表）。
 *
 * 设计：纯逻辑、无 MCU 头文件，可以在 PC 上直接测试。
 * 时间由调用方传入 now_ms（通常就是 board.h 的 millis()），
 * 模块内部保存起止时刻，返回累计毫秒数——不依赖任何硬件。
 *
 * 使用顺序（app.c 里）：
 *   run_timer_reset();
 *   run_timer_start(now);        // 按下启动键的那一拍
 *   run_timer_elapsed_ms(now);   // 随时读，未启动时为 0
 *   run_timer_stop(now);         // 停稳后停表，之后 elapsed 固定
 */
#ifndef RUN_TIMER_H
#define RUN_TIMER_H

#include <stdint.h>

/** 复位：清空起止时刻与运行标志（上电/重新开始前调用）。 */
void run_timer_reset(void);

/**
 * 开始计时。
 * @param now_ms 当前毫秒时基；重复 start 不会重开，返回后 running=1。
 */
void run_timer_start(uint32_t now_ms);

/**
 * 停止计时（停表）。
 * @param now_ms 当前毫秒时基；未在运行时调用无副作用。
 */
void run_timer_stop(uint32_t now_ms);

/** 是否正在计时：1=在走，0=未启动或已停表。 */
uint8_t run_timer_is_running(void);

/**
 * 累计运行时长（毫秒）。
 * @param now_ms 当前毫秒时基
 * @return 运行中返回 now_ms - 起点；已停表返回停表时刻 - 起点；未启动返回 0。
 *         内部按无符号差值处理 millis() 回绕。
 */
uint32_t run_timer_elapsed_ms(uint32_t now_ms);

#endif /* RUN_TIMER_H */
