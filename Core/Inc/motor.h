/**
 * @file    motor.h
 * @brief   电机驱动模块接口：把“带符号的速度指令”翻译成 L298N 的方向 + PWM。
 *
 * 指令范围 -1000..+1000，正=前进、负=后退、0=滑行；
 * 具体引脚（IN1~IN4 / ENA / ENB）在 board.c，本模块不碰寄存器。
 */
#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/** 初始化：上电先滑行，保证轮子不乱转（由 app_init 调用）。 */
void motor_init(void);

/**
 * 设置左右轮速度。
 * @param left  左轮 -1000..+1000（内部乘 MOTOR_L_SIGN 纠向，超出限幅）
 * @param right 右轮 -1000..+1000（同样纠向）
 * 注意：符号约定是“车前进为正”，左右镜像安装相反时改 config.h 的 SIGN。
 */
void motor_set(int16_t left, int16_t right);

/** 短路制动：两路 IN=1 且 EN=1，电机绕组短接，快速停住（停车最后一段用）。 */
void motor_brake(void);

/** 自由滑行：PWM=0、IN=00，电机不带电，靠惯性（停车完成后、故障时用）。 */
void motor_coast(void);

#endif /* MOTOR_H */
