/**
 * @file    stub_board.c
 * @brief   PC 端测试替身：假时间、假传感器、记录 PWM 与方向。
 */
#include "board.h"
#include "config.h"

static uint32_t s_ms;
static uint8_t  s_ir_raw;          /* 原始电平，bit0=L bit1=C bit2=R */
static int16_t  s_pwm[2];
static uint8_t  s_dir[2][2];

void stub_advance(uint32_t ms)
{
    s_ms += ms;
}

void stub_set_mask(uint8_t mask)
{
#if IR_ACTIVE_LOW
    s_ir_raw = (uint8_t)((~mask) & 0x07u);
#else
    s_ir_raw = (uint8_t)(mask & 0x07u);
#endif
}

int16_t stub_pwm(uint8_t ch)
{
    return (ch < 2u) ? s_pwm[ch] : 0;
}

int stub_braked(uint8_t ch)
{
    return ch < 2u && s_dir[ch][0] == 1u && s_dir[ch][1] == 1u &&
           s_pwm[ch] == (int16_t)PWM_ARR;
}

int stub_reversed(uint8_t ch)
{
    return ch < 2u && s_dir[ch][0] == 0u && s_dir[ch][1] == 1u;
}

uint32_t millis(void)
{
    return s_ms;
}

void board_tick_1ms(void)
{
    s_ms++;
}

void board_init(void)
{
}

void led_set(int on)
{
    (void)on;
}

/* K1 按键替身：默认松开（0），测试里用 stub_set_key(1) 模拟按下 */
static int s_key;

void stub_set_key(int pressed)
{
    s_key = pressed;
}

int key_pressed(void)
{
    return s_key;
}

int key_start_pressed(void)
{
    return s_key;
}

static int s_beep;

int stub_beep(void)
{
    return s_beep;
}

void beep_set(int on)
{
    s_beep = on;
}

uint16_t battery_mv(void)
{
    return 12000;
}

void bsp_motor_pwm(uint8_t ch, uint16_t duty)
{
    if (ch < 2u) {
        s_pwm[ch] = (duty > PWM_ARR) ? (int16_t)PWM_ARR : (int16_t)duty;
    }
}

void bsp_motor_dir(uint8_t ch, uint8_t in_a, uint8_t in_b)
{
    if (ch < 2u) {
        s_dir[ch][0] = in_a;
        s_dir[ch][1] = in_b;
    }
}

int bsp_ir_read(uint8_t idx)
{
    return (int)((s_ir_raw >> idx) & 1u);
}

void dbg_write(const char *s)
{
    (void)s;
}

void dbg_printf(const char *fmt, ...)
{
    (void)fmt;
}