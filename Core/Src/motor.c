/**
 * @file    motor.c
 * @brief   L298N 双路电机：把 -1000..+1000 的指令翻译成 方向 + PWM。
 *
 * 硬件对应（详见 board.c 文件头）：
 *   左轮：IN1=PB0  IN2=PB1  ENA=PA6 (TIM3_CH1)
 *   右轮：IN3=PB10 IN4=PB11 ENB=PA7 (TIM3_CH2)
 *
 * 符号约定：正 = 车前进。左右电机镜像安装，真实方向反了改 config.h 的
 * MOTOR_L_SIGN / MOTOR_R_SIGN（±1），不要交换电源线。
 */
#include "motor.h"
#include "board.h"
#include "config.h"

/** 把值夹到 [lo, hi]，防止上层传入越界指令把 PWM 算溢。 */
static int16_t clamp(int16_t v, int16_t lo, int16_t hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/**
 * 输出一路电机：正转 IN=10，反转 IN=01，0 则 IN=00 并关 PWM。
 * @param ch 0=左，1=右
 * @param v  已乘过方向系数的 -1000..+1000
 * 占空比换算：duty = |v|/1000 * (PWM_ARR+1)，四舍五入不取整到 0 导致低速不动。
 */
static void set_one(uint8_t ch, int16_t v)
{
    if (v > 0) {
        /* 正转：上桥（IN1 或 IN3）导通，PWM 压占空比 */
        bsp_motor_dir(ch, 1, 0);
        bsp_motor_pwm(ch, (uint16_t)((int32_t)v * PWM_ARR / 1000));
    } else if (v < 0) {
        /* 反转：下桥（IN2 或 IN4）导通 */
        bsp_motor_dir(ch, 0, 1);
        bsp_motor_pwm(ch, (uint16_t)((int32_t)(-v) * PWM_ARR / 1000));
    } else {
        /* 0：滑行，两管全关 */
        bsp_motor_dir(ch, 0, 0);
        bsp_motor_pwm(ch, 0);
    }
}

void motor_init(void)
{
    motor_coast();      /* 上电默认滑行，避免上电瞬间乱转 */
}

void motor_set(int16_t left, int16_t right)
{
    int16_t ch_l = left;
    int16_t ch_r = right;

#if MOTOR_LR_SWAP
    /* 左右电机通道接反的软件纠正：逻辑左轮指令送到通道 1，逻辑右轮送通道 0 */
    ch_l = right;
    ch_r = left;
#endif

    /* 先纠镜像方向，再限幅；乘法溢出在 int 范围内（1000*1 安全） */
    ch_l = clamp((int16_t)(ch_l * MOTOR_L_SIGN), -1000, 1000);
    ch_r = clamp((int16_t)(ch_r * MOTOR_R_SIGN), -1000, 1000);

    set_one(0, ch_l);
    set_one(1, ch_r);
}

void motor_brake(void)
{
    /* 两路下桥同时导通（IN1=IN2=1 且 EN=1），电机绕组短路，反电势制动 */
    bsp_motor_dir(0, 1, 1);
    bsp_motor_dir(1, 1, 1);
    bsp_motor_pwm(0, PWM_ARR);
    bsp_motor_pwm(1, PWM_ARR);
}

void motor_coast(void)
{
    /* 先撤 PWM 再改方向，避免短暂全导通把车“弹”一下 */
    bsp_motor_pwm(0, 0);
    bsp_motor_pwm(1, 0);
    bsp_motor_dir(0, 0, 0);
    bsp_motor_dir(1, 0, 0);
}
