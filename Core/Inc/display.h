/**
 * @file    display.h
 * @brief   OLED 显示接口（题目二：屏幕显示计时）。
 *
 * 硬件：0.96 寸 SSD1306，128x64，I2C 四线（VCC/GND/SCL/SDA），
 *       7 位地址 0x3C，接在 I2C1：PB6=SCL、PB7=SDA（见 board.c）。
 *
 * 布局约定（题目二评分表：布局与授课不同 + 显示含毫秒 才拿 21~30 分）：
 *   - 顶部显示累计时间 SS.mmm（秒 + 毫秒），中部显示遥测数据，底部显示运行状态。
 *
 * 约定：display.c 只在固件里实现，PC 端测试用假 I2C 抓帧（见 tests/）。
 */
#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>
#include "telemetry.h"
#include "route.h"

/** 初始化 OLED：复位、关显示、清屏、开显示。重复调用安全。 */
void display_init(void);

/** 清除画布（只清 RAM 缓冲，不刷新屏幕）。 */
void display_clear(void);

/**
 * 顶部显示累计时间，格式为秒和三位毫秒，例如 12.345。
 */
void display_show_time(uint32_t elapsed_ms);

/** 更新顶部计时及中部遥测数据，保留底部状态。 */
void display_show_readings(uint32_t elapsed_ms, const telemetry_frame_t *frame);

/**
 * 底部状态条写一行文字（最多 16 个字符，ASCII）。
 * @param status 以 '\0' 结尾的字符串，调用方保证在显示期间有效。
 */
void display_show_status(const char *status);

/**
 * 中部路线进度行（y=24..39，1 倍 ASCII，最多 16 字符）：
 *   cross_no == 0    -> "P=00 ----"
 *   cross_no >= 1    -> "P=03 LEFT"（两位序号 + 路线表指令文字）
 * 指令文字：STRAIGHT / LEFT / RIGHT / CLIMB / STOP。
 * 只改中部区域，不动顶部时间与底部状态条。
 */
void display_show_progress(uint8_t cross_no, route_cmd_t cmd);

#endif /* DISPLAY_H */
