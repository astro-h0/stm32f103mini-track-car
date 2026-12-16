/**
 * @file    board.h
 * @brief   板级抽象（BSP）接口：时间基准、LED、按键、电池、功率级与红外原始电平。
 *
 * 设计原则
 * --------
 * 1. 本层不包含任何 MCU 头文件，只暴露原型；实现只在 board.c。
 * 2. 上层（motor/ir_sensor/app）只依赖这里，不直接碰寄存器，
 *    因此 PC 端测试可以用 tests/stub_board.c 顶替，无需硬件。
 * 3. 引脚分配集中在 board.c 文件头，改板只改 board.c。
 */
#ifndef BOARD_H
#define BOARD_H

#include <stdint.h>

/* ---- 系统 ---- */
/** 上电初始化：时钟(假定 SystemInit 已完成)、GPIO、TIM3 PWM、USART1、SysTick（不启用 ADC/SPI1）。 */
void     board_init(void);

/** 1ms 节拍：SysTick 中断里调用（BOARD_OWNS_SYSTICK=1 时由 board.c 自己挂在 SysTick_Handler）。 */
void     board_tick_1ms(void);

/** 返回上电以来的毫秒数（0..2^32-1 回绕，差值比较时按无符号处理）。 */
uint32_t millis(void);

/* ---- 人机 ---- */
/** 板载 LED1（PC2）：on!=0 点亮（低电平亮）。 */
void     led_set(int on);

/** 蜂鸣器（PC1，推挽输出；MINI 底板 J7 31-32 跳帽）：on!=0 鸣叫；电平由 config.h 的 BEEP_ACTIVE_LOW 决定。 */
void     beep_set(int on);

/** 自接按键（PB5，低有效）：按下返回 1。当前流程未使用，预留给“开始/暂停”。 */
int      key_pressed(void);

/** 板载 KEY1（PA0，低有效）：题目二“按下启动键开始寻迹并计时”用；按下返回 1，未消抖。 */
int      key_start_pressed(void);

/* ---- OLED 用的 I2C1（PB6=SCL / PB7=SDA） ---- */
/** 初始化 I2C1 与 PB6/PB7 复用开漏，速率取 config.h 的 OLED_I2C_HZ。board_init() 已自动调用。 */
void     board_i2c_init(void);

/**
 * 阻塞式 I2C 写：向 7 位地址 addr7 连续写 len 字节。
 * @return 0=成功；-1=总线忙/超时/NACK（模块没接或线松时，调用方丢掉这帧继续跑）。
 */
int      board_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len);

/* ---- 电池 ---- */
/** 电池电压（mV）：本车不接分压（PC1 给蜂鸣器），固定返回 0，接口保留。 */
uint16_t battery_mv(void);

/* ---- 功率级：motor.c 只依赖这三个 ---- */
/**
 * 设置某路 PWM 占空比。
 * @param ch   0=左轮(ENA/PA6)，1=右轮(ENB/PA7)
 * @param duty 0..PWM_ARR(7199)，0=不导通，7199≈100%
 */
void     bsp_motor_pwm(uint8_t ch, uint16_t duty);

/**
 * 设置某路方向（L298N 的 IN1/IN2 或 IN3/IN4）。
 * @param ch    0=左轮，1=右轮
 * @param in_a  真值表里的 IN1（左）或 IN3（右）
 * @param in_b  真值表里的 IN2（左）或 IN4（右）
 * 00=滑行，10=正转，01=反转，11=短路制动（此时 PWM 给满）。
 */
void     bsp_motor_dir(uint8_t ch, uint8_t in_a, uint8_t in_b);

/* ---- 红外原始电平：0/1，未做极性转换 ---- */
/**
 * 读一路红外模块 DO 的原始电平。
 * @param idx 0=L(PA1)，1=C(PA2)，2=R(PA3)
 * @return    0 或 1；极性由 config.h 的 IR_ACTIVE_LOW 在 ir_sensor.c 里统一处理。
 */
int      bsp_ir_read(uint8_t idx);

/* ---- 调试串口 USART1 115200-8-N-1 ---- */
/** 发送以 '\0' 结尾的字符串；内部把 '\n' 自动转成 "\r\n"。 */
void     dbg_write(const char *s);

/** 极简格式化输出（%d %u %x %s %c %%），单行缓冲 96 字节，不依赖 stdio。 */
void     dbg_printf(const char *fmt, ...);

#endif /* BOARD_H */
