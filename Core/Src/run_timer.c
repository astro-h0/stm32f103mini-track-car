/**
 * @file    run_timer.c
 * @brief   单次运行计时器：启动键按下起算，停稳停表（纯逻辑，无 MCU 依赖）。
 *
 * 语义（与 run_timer.h 契约一致）：
 *   - reset 之前一律视为“未启动”，elapsed 返回 0；
 *   - 首次 start 记录起点，running=1；重复 start 是空操作（不重开、不改起点）；
 *   - stop 只在 running 时冻结终点，未运行时无副作用；
 *   - 单次计时：停表后 start 不再重开，要重新计时必须先 reset；
 *   - 所有时间差按 uint32_t 无符号相减，millis() 回绕时结果仍然正确。
 */
#include "run_timer.h"

/* 起点/终点都按无符号差值使用，回绕（0xFFFFFFFF -> 0）自然正确。 */
static uint32_t s_start_ms;
static uint32_t s_stop_ms;
static uint8_t  s_started;   /* 是否已 start 过（停表后仍为 1） */
static uint8_t  s_running;   /* 是否正在走 */

void run_timer_reset(void)
{
    s_start_ms = 0u;
    s_stop_ms  = 0u;
    s_started  = 0u;
    s_running  = 0u;
}

void run_timer_start(uint32_t now_ms)
{
    if (s_started != 0u) {
        /* 重复 start（包括停表后再 start）：单次计时器不重开，等 reset。 */
        return;
    }
    s_start_ms = now_ms;
    s_started  = 1u;
    s_running  = 1u;
}

void run_timer_stop(uint32_t now_ms)
{
    if (s_running == 0u) {
        return;
    }
    s_stop_ms = now_ms;
    s_running = 0u;
}

uint8_t run_timer_is_running(void)
{
    return s_running;
}

uint32_t run_timer_elapsed_ms(uint32_t now_ms)
{
    if (s_started == 0u) {
        return 0u;
    }
    if (s_running != 0u) {
        return now_ms - s_start_ms;
    }
    return s_stop_ms - s_start_ms;
}
