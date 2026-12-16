/**
 * @file    display.h
 * @brief   OLED 显示接口（题目二：屏幕显示计时）。
 *
 * 硬件：0.96 寸 SSD1306，128x64，I2C 四线（VCC/GND/SCL/SDA），
 *       7 位地址 0x3C，接在 I2C1：PB6=SCL、PB7=SDA（见 board.c）。
 *
 * 布局约定（题目二评分表：布局与授课不同 + 显示含毫秒 才拿 21~30 分）：
 *   - 顶部大字区：累计时间，格式 SS.mmm（秒 + 毫秒），上电后从 0 开始走；
 *   - 底部状态条：一行小字，显示 READY / RUN / STOP / 圈数 等。
 *
 * 约定：display.c 只在固件里实现，PC 端测试用假 I2C 抓帧（见 tests/）。
 */
#ifndef DISPLAY_H
#define DISPLAY_H

#include <stdint.h>

/** 初始化 OLED：复位、关显示、清屏、开显示。重复调用安全。 */
void display_init(void);

/** 清除画布（只清 RAM 缓冲，不刷新屏幕）。 */
void display_clear(void);

/**
 * 顶部大字显示累计时间。
 * @param elapsed_ms 从启动键按下起算的毫秒数（0..999999）
 * 格式固定为 "SS.mmm"（秒 + 3 位毫秒），例：12.345。
 */
void display_show_time(uint32_t elapsed_ms);

/**
 * 底部状态条写一行文字（最多 16 个字符，ASCII）。
 * @param status 以 '\0' 结尾的字符串，调用方保证在显示期间有效。
 */
void display_show_status(const char *status);

#endif /* DISPLAY_H */