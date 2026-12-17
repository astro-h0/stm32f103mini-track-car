/**
 * @file    board.c
 * @brief   STM32F103RCT6（野火 MINI 核心板）寄存器级 BSP，不依赖 HAL / SPL 的 .c 实现。
 *
 * 引脚分配（与 docs/01 接线表一致）
 * ---------------------------------
 *   PA6  TIM3_CH1 -> L298N ENA（左轮 PWM，10kHz）
 *   PA7  TIM3_CH2 -> L298N ENB（右轮 PWM，10kHz）
 *   PB0  -> IN1      PB1  -> IN2       左轮方向
 *   PB10 -> IN3      PB11 -> IN4       右轮方向
 *   PA1/PA2/PA3 -> 红外 L/C/R，上拉输入（模块用 3.3V 供电）
 *   PA9/PA10 -> USART1 调试串口 115200-8-N-1
 *   PC2  -> 板载 LED1，低电平亮
 *   PB5  -> 自接按键（低有效，当前流程未用，预留）
 *   PA0  -> 板载 KEY1（低有效），“按下启动键开始寻迹”用它（key_start_pressed）
 *   PB6/PB7 -> OLED I2C1（SCL/SDA），SSD1306 0x3C（见 config.h）
 *   PC1  -> 蜂鸣器（野火 MINI 底板 J7 31-32 跳帽；低电平响，见 config.h）
 *
 * 时钟假定
 * --------
 * SystemInit() 已把 HCLK/PCLK2 配到 72MHz（模板的 system_stm32f10x.c 默认 SYSCLK_FREQ_72MHz）。
 * 若改晶振（非 8MHz），必须同步改 stm32f10x.h 的 HSE_VALUE，否则串口波特率、PWM 频率、
 * SysTick 1ms 全部跟着错。
 *
 * 为什么自己写寄存器而不全用 SPL
 * ------------------------------
 * 本工程只用到几个外设，寄存器初始化只有几十行；好处是 BSP 自包含、工程不必把
 * StdPeriph 的 .c 全部编进来，也避免和模板里 SysTick_Handler 重复定义。
 */
#include "board.h"
#include "config.h"

#include <stdarg.h>

/* ---- MCU 头文件选择：SPL 工程与 HAL/CubeMX 工程都能编 ---- */
#if defined(STM32F10X_MD) || defined(STM32F10X_HD) || defined(STM32F10X_CL) || defined(STM32F10X_XL) \
    || defined(USE_STDPERIPH_DRIVER)
  #include "stm32f10x.h"
#elif defined(STM32F103xB) || defined(STM32F103xE) || defined(STM32F1)
  #include "stm32f1xx.h"
#else
  #include "stm32f10x.h"
#endif

#define CLK_HZ   BOARD_CLOCK_HZ

/* ---- 蜂鸣器引脚 ----
 * 野火 MINI 底板：蜂鸣器在 PC1，且必须盖好 J7 的 31-32 跳帽才接通
 * （PC1 上另一个 J7 1-2 跳帽是电位器，两个跳帽只能盖一个）。
 * 若 PC1 这路硬件坏了（进水/三极管击穿），把下面两行换成别的空闲脚
 * （例如 PA8 / PB9）外接一个有源蜂鸣器模块即可，其它代码不用动。 */
#define BEEP_GPIO GPIOC
#define BEEP_BIT  1u       /* 原厂 PC1；改成外接脚时只动这两行 */

/* ---- 自接按键（默认 PB5）----
 * 预留按键，当前流程未使用；单圈模式的启动键见下面的 KEY_START_GPIO(PA0)。 */
#define KEY_GPIO  GPIOB
#define KEY_BIT   5u

/* ---- 板载 KEY1（启动键）----
 * 题目二：小车放在起始位，按下启动键立即开始计时 + 起步。
 * 野火 MINI 的 KEY1 = PA0（内部上拉，按下读到 0）。 */
#define KEY_START_GPIO  GPIOA
#define KEY_START_BIT   0u

/* ===================== 时间基准（1ms 节拍） =====================
 * s_ms 由 SysTick 中断每 1ms 自增一次；主循环只读。
 * 所有超时/计时都用无符号差值 (now - t0) 比较，天然处理 2^32 回绕。
 */
static volatile uint32_t s_ms;

/** SysTick 中断入口服务：1ms 计一次；也可由上层其它 1ms 中断调用。 */
void board_tick_1ms(void)
{
    s_ms++;
}

/** 返回上电以来的毫秒数。 */
uint32_t millis(void)
{
    return s_ms;
}

#if BOARD_OWNS_SYSTICK
/* 独立工程由 BSP 自己挂 SysTick；CubeMX 工程把 BOARD_OWNS_SYSTICK 置 0，
   并把 board_tick_1ms() 加进工程已有的 SysTick_Handler，避免重复定义。 */
void SysTick_Handler(void)
{
    board_tick_1ms();
}
#endif

/* ===================== GPIO 小工具 =====================
 * cfg 为 4bit：MODE[1:0] CNF[1:0]
 *   0x0 模拟输入   0x4 浮空输入   0x8 上拉/下拉输入
 *   0x2 推挽输出2M 0x3 推挽输出50M
 *   0xB 复用推挽50M
 */
/**
 * 配置一个 GPIO 的 4bit 模式/功能字（CRL 管 0..7，CRH 管 8..15）。
 * @param g   GPIOA/B/C
 * @param pin 0..15
 * @param cfg MODE[1:0] CNF[1:0] 组合，常用值见上面的表
 * 说明：用读-改-写保证同组其它引脚配置不变；寄存器上电默认 0x44444444（浮空输入）。
 */
static void gpio_cfg(GPIO_TypeDef *g, uint8_t pin, uint8_t cfg)
{
    uint32_t v = (uint32_t)cfg;
    if (pin < 8u) {
        g->CRL = (g->CRL & ~(0xFu << (pin * 4u))) | (v << (pin * 4u));
    } else {
        uint8_t p = (uint8_t)(pin - 8u);
        g->CRH = (g->CRH & ~(0xFu << (p * 4u))) | (v << (p * 4u));
    }
}

/* ===================== TIM3 PWM（10kHz，CH1=PA6 / CH2=PA7） =====================
 * 时钟 PCLK1=36MHz，定时器时钟 = 2×PCLK1 = 72MHz（APB1 预分频≠1 时翻倍）。
 * PSC=0 -> 计数频率 72MHz；ARR=7199 -> 72MHz/(7199+1)=10kHz。
 * 10kHz 高于人耳、低于 L298N 开关损耗上限，电机两端再并 0.1µF 可压火花。
 */
static void tim3_pwm_init(void)
{
    TIM3->PSC  = 0;
    TIM3->ARR  = PWM_ARR;
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;

    /* OC1M=110 (PWM1) + OC1PE；OC2M=110 + OC2PE */
    TIM3->CCMR1 = (6u << 4) | (1u << 3) | (6u << 12) | (1u << 11);
    TIM3->CCER  = (1u << 0) | (1u << 4);       /* CC1E, CC2E */
    TIM3->CR1   = (1u << 7) | (1u << 0);       /* ARPE, CEN */
}

/* ===================== USART1（PA9=TX / PA10=RX，115200-8-N-1） ===================== */
static void usart1_init(void)
{
    /* BRR = PCLK2 / 波特率 = 72MHz / 115200 = 625（0x271） */
    /* 这里用整数除法：625 与真实值误差 0%，串口助手能稳定收 */
    USART1->BRR = (uint16_t)((CLK_HZ + 115200u / 2u) / 115200u);
    USART1->CR1 = (1u << 13) | (1u << 3) | (1u << 2);   /* UE, TE, RE */
}

/**
 * 阻塞发送一个字符串（轮询 TXE，不用中断/DMA）。
 * 调试口数据量小（100ms 一行），阻塞几十 µs 对 5ms 控制环无影响；
 * '\n' 自动补 '\r'，串口助手/终端换行不歪。
 */
void dbg_write(const char *s)
{
    while (*s) {
        uint8_t ch = (uint8_t)*s++;
        if (ch == (uint8_t)'\n') {
            while (!(USART1->SR & (1u << 7))) { }     /* TXE */
            USART1->DR = (uint8_t)'\r';               /* 终端换行统一 CRLF */
        }
        while (!(USART1->SR & (1u << 7))) { }         /* TXE */
        USART1->DR = ch;
    }
}

/* ==================== 极简格式化（不依赖 stdio/vsnprintf） ====================
 * MicroLIB 下的 vsnprintf 会增加不少代码体积，这里只用 6 个格式符就够遥测。
 * 支持：%d %u %x %s %c %%；不支持宽度/精度/长整型，遇到未知格式原样输出。
 * 单帧缓冲 96 字节：遥测一行约 60 字节，留余量且不占太多栈。
 */
static char *u2str(char *p, uint32_t v, uint32_t base, int upper)
{
    char tmp[16];
    uint8_t n = 0;

    do {
        uint32_t d = v % base;
        tmp[n++] = (char)((d < 10u) ? ('0' + (char)d)
                                    : ((upper ? 'A' : 'a') + (char)(d - 10u)));
        v /= base;
    } while ((v != 0u) && (n < sizeof(tmp)));

    while (n > 0u) {
        *p++ = tmp[--n];
    }
    return p;
}

/** 有符号整数转字符串；INT32_MIN 用 -(v+1)+1 规避溢出。 */
static char *i2str(char *p, int32_t v)
{
    uint32_t u;

    if (v < 0) {
        *p++ = '-';
        u = (uint32_t)(-(v + 1)) + 1u;
    } else {
        u = (uint32_t)v;
    }
    return u2str(p, u, 10u, 0);
}

void dbg_printf(const char *fmt, ...)
{
    char   buf[96];
    char  *p   = buf;
    char  *end = buf + sizeof(buf) - 1;
    va_list ap;

    va_start(ap, fmt);

    while ((*fmt != '\0') && (p < end)) {
        if (*fmt != '%') {
            *p++ = *fmt++;
            continue;
        }
        if (p > (end - 12)) {
            break;                          /* 剩下的放不下，丢弃 */
        }
        ++fmt;
        switch (*fmt) {
        case 'd': p = i2str(p, va_arg(ap, int));                 ++fmt; break;
        case 'u': p = u2str(p, va_arg(ap, unsigned int), 10u, 0); ++fmt; break;
        case 'x': p = u2str(p, va_arg(ap, unsigned int), 16u, 0); ++fmt; break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            while ((s != 0) && (*s != '\0') && (p < end)) {
                *p++ = *s++;
            }
            ++fmt;
            break;
        }
        case 'c':
            *p++ = (char)va_arg(ap, int);
            ++fmt;
            break;
        case '%':
            *p++ = '%';
            ++fmt;
            break;
        default:
            *p++ = '%';                       /* 未识别格式原样输出 */
            break;
        }
    }
    va_end(ap);

    *p = '\0';
    dbg_write(buf);
}

/* ===================== 电池电压（本车不接分压） =====================
 * PC1 已用于蜂鸣器（MINI 底板 J7 31-32 跳帽），这里不再做 ADC 采样：
 * battery_mv() 保留接口并返回 0，app.c 的“读数不合理则跳过低压保护”生效。
 * 若以后要恢复电池检测，换一个空闲模拟脚专门实现，不要再占用 PC1。
 */

/* ===================== 初始化 =====================
 * 顺序：外设时钟 -> ADC 预分频(仅为兼容保留) -> GPIO 模式 -> TIM3 -> SysTick -> USART1。
 * 全部采用“写寄存器 + 不打印”，避免初始化没完成就调用 dbg_printf。
 * 注意：不初始化 SPI1，PA4~PA7 才可安全做 GPIO/PWM。
 */
void board_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN
                  | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_ADC1EN | RCC_APB2ENR_USART1EN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    /* ADC 时钟 = PCLK2/6 = 12MHz（复位默认 /2 = 36MHz，超过 14MHz 上限） */
    RCC->CFGR = (RCC->CFGR & ~(3u << 14)) | (2u << 14);

    /* PWM：PA6 / PA7 复用推挽 50MHz */
    gpio_cfg(GPIOA, 6, 0xB);
    gpio_cfg(GPIOA, 7, 0xB);

    /* 方向：PB0 PB1 PB10 PB11 推挽 2MHz */
    gpio_cfg(GPIOB, 0, 0x2);
    gpio_cfg(GPIOB, 1, 0x2);
    gpio_cfg(GPIOB, 10, 0x2);
    gpio_cfg(GPIOB, 11, 0x2);

    /* 红外：PA1..PA3 上拉输入（PA4/PA5 是板载 SPI-FLASH，不碰） */
    gpio_cfg(GPIOA, 1, 0x8);
    gpio_cfg(GPIOA, 2, 0x8);
    gpio_cfg(GPIOA, 3, 0x8);
    GPIOA->ODR |= (1u << 1) | (1u << 2) | (1u << 3);

    /* 串口：PA9 复用推挽，PA10 上拉输入 */
    gpio_cfg(GPIOA, 9, 0xB);
    gpio_cfg(GPIOA, 10, 0x8);
    GPIOA->ODR |= (1u << 10);

    /* 按键 K1：上拉输入（低有效），调试模式靠它起步 */
    gpio_cfg(KEY_GPIO, KEY_BIT, 0x8);
    KEY_GPIO->ODR |= (1u << KEY_BIT);

    /* 板载 KEY1（PA0）：上拉输入，题目二的启动键 */
    gpio_cfg(KEY_START_GPIO, KEY_START_BIT, 0x8);
    KEY_START_GPIO->ODR |= (1u << KEY_START_BIT);

    /* 蜂鸣器：推挽输出，上电默认静音（MINI 底板：J7 31-32 跳帽盖好才有声） */
    gpio_cfg(BEEP_GPIO, BEEP_BIT, 0x2);
#if BEEP_ACTIVE_LOW
    BEEP_GPIO->BSRR = (1u << BEEP_BIT);   /* 高 = 不响 */
#else
    BEEP_GPIO->BRR  = (1u << BEEP_BIT);   /* 低 = 不响 */
#endif

    /* LED1：PC2 推挽，默认熄灭（高） */
    gpio_cfg(GPIOC, 2, 0x2);
    GPIOC->BSRR = (1u << 2);

    tim3_pwm_init();

    /* OLED 用的 I2C1（PB6=SCL / PB7=SDA，400kHz） */
    board_i2c_init();

#if BOARD_OWNS_SYSTICK
    (void)SysTick_Config(CLK_HZ / 1000u);
#endif

    usart1_init();
}

/* ===================== 人机 ===================== */
/** 板载 LED1（PC2）：低电平点亮（板上有上拉/限流，直接推挽即可）。 */
void led_set(int on)
{
    if (on) {
        GPIOC->BRR  = (1u << 2);      /* 板载 LED1 低电平亮 */
    } else {
        GPIOC->BSRR = (1u << 2);
    }
}

/** 蜂鸣器（默认 PC1，推挽；MINI 底板 J7 31-32 跳帽）：on!=0 鸣叫，电平由 BEEP_ACTIVE_LOW 决定。 */
void beep_set(int on)
{
#if BEEP_ACTIVE_LOW
    if (on) { BEEP_GPIO->BRR = (1u << BEEP_BIT); } else { BEEP_GPIO->BSRR = (1u << BEEP_BIT); }
#else
    if (on) { BEEP_GPIO->BSRR = (1u << BEEP_BIT); } else { BEEP_GPIO->BRR = (1u << BEEP_BIT); }
#endif
}

/** 自接按键 K1（默认 PB5，见文件头的 KEY_GPIO/KEY_BIT）低有效：按下读到 0。 */
int key_pressed(void)
{
    return ((KEY_GPIO->IDR & (1u << KEY_BIT)) == 0u);
}

/** 板载 KEY1（PA0，低有效）：题目二的启动键，未消抖（消抖在 app.c）。 */
int key_start_pressed(void)
{
    return ((KEY_START_GPIO->IDR & (1u << KEY_START_BIT)) == 0u);
}

/* ===================== 电池 ===================== */
/**
 * 电池电压（mV）：本车不接分压（PC1 已给蜂鸣器），固定返回 0。
 * app.c 在 INIT 里发现读数 <3000 会自动跳过低压判断，不会误报故障。
 */
uint16_t battery_mv(void)
{
    return 0u;
}

/* ===================== 功率级 ===================== */
/**
 * 设置某路 PWM 占空比（直接写 TIM3->CCR）。
 * @param ch   0=CH1(左轮)，1=CH2(右轮)
 * @param duty 0..PWM_ARR，超出按 PWM_ARR 处理
 */
void bsp_motor_pwm(uint8_t ch, uint16_t duty)
{
    if (duty > PWM_ARR) {
        duty = PWM_ARR;
    }
    if (ch == 0u) {
        TIM3->CCR1 = duty;
    } else {
        TIM3->CCR2 = duty;
    }
}

/**
 * 写 L298N 方向脚：用 BSRR/BRR 原子置位/复位，避免读-改-写时被中断打断。
 * @param ch   0=左(IN1=PB0,IN2=PB1)，1=右(IN3=PB10,IN4=PB11)
 * @param in_a 对应 IN1/IN3 电平
 * @param in_b 对应 IN2/IN4 电平
 */
void bsp_motor_dir(uint8_t ch, uint8_t in_a, uint8_t in_b)
{
    if (ch == 0u) {
        if (in_a) { GPIOB->BSRR = (1u << 0); } else { GPIOB->BRR = (1u << 0); }
        if (in_b) { GPIOB->BSRR = (1u << 1); } else { GPIOB->BRR = (1u << 1); }
    } else {
        if (in_a) { GPIOB->BSRR = (1u << 10); } else { GPIOB->BRR = (1u << 10); }
        if (in_b) { GPIOB->BSRR = (1u << 11); } else { GPIOB->BRR = (1u << 11); }
    }
}

/**
 * 读红外模块 DO 原始电平（未做极性转换）。
 * @param idx 0=L(PA1)，1=C(PA2)，2=R(PA3)；越界返回 0
 */
int bsp_ir_read(uint8_t idx)
{
    if (idx >= IR_NUM) {
        return 0;
    }
    return (int)((GPIOA->IDR >> (1u + idx)) & 1u);
}

/* ===================== I2C1（PB6=SCL / PB7=SDA，400kHz） =====================
 * 只实现 OLED 需要的阻塞写：START -> 地址(W) -> N 字节 -> STOP。
 * 总线挂死/模块没接时全部走超时返回 -1，调用方（display.c）丢帧继续跑，
 * 绝不在 BSP 里死等——5ms 控制环不能被一块屏拖崩。
 */
#define I2C_TIMEOUT_LOOPS  20000u
#define I2C_WRITE_ERRORS   (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)

static int i2c_wait_flag(uint16_t flag)
{
    uint32_t n = I2C_TIMEOUT_LOOPS;

    do {
        uint16_t status = I2C1->SR1;
        if (status & I2C_WRITE_ERRORS) { return -1; }
        if (status & flag) { return 0; }
    } while (--n != 0u);
    return -1;
}

static int i2c_abort_write(void)
{
    if (I2C1->SR2 & I2C_SR2_MSL) {
        I2C1->CR1 |= I2C_CR1_STOP;
    }
    I2C1->SR1 = (uint16_t)~I2C_WRITE_ERRORS;
    return -1;
}

/** 初始化 I2C1：PB6/PB7 复用开漏，400kHz（APB1=36MHz）。board_init 已调用。 */
void board_i2c_init(void)
{
    const uint32_t pclk_hz = CLK_HZ / 2u;
    const uint32_t pclk_mhz = pclk_hz / 1000000u;

    /* PB6/PB7：复用开漏 50MHz（CNF=11, MODE=11 -> 0xF） */
    gpio_cfg(GPIOB, 6, 0xF);
    gpio_cfg(GPIOB, 7, 0xF);

    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    I2C1->CR1 = 0;                                      /* 配置期间先关 */
    I2C1->CR2 = (uint16_t)pclk_mhz;
#if OLED_I2C_HZ <= 100000u
    I2C1->CCR = (uint16_t)(pclk_hz / (2u * OLED_I2C_HZ));
    I2C1->TRISE = (uint16_t)(pclk_mhz + 1u);
#else
    /* Fast mode, duty cycle 2: T_low = 2*CCR, T_high = CCR. */
    I2C1->CCR = (uint16_t)(I2C_CCR_FS | (pclk_hz / (3u * OLED_I2C_HZ)));
    I2C1->TRISE = (uint16_t)(pclk_mhz * 3u / 10u + 1u);
#endif
    I2C1->CR1 = I2C_CR1_PE;
}

/** 向 7 位地址 addr7 连续写 len 字节，返回 0=成功 / -1=超时或 NACK。 */
int board_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    uint32_t n;

    if ((I2C1->CR1 & I2C_CR1_PE) == 0u) {
        board_i2c_init();
    }

    /* 上次异常可能留下 BUSY：等空闲，超时就软复位 I2C1 */
    n = I2C_TIMEOUT_LOOPS;
    while ((I2C1->SR2 & I2C_SR2_BUSY) != 0u) {
        if (--n == 0u) {
            I2C1->CR1 = I2C_CR1_SWRST;
            board_i2c_init();
            return -1;
        }
    }

    I2C1->CR1 |= I2C_CR1_START;
    if (i2c_wait_flag(I2C_SR1_SB) != 0) {
        return i2c_abort_write();
    }

    I2C1->DR = (uint8_t)((uint8_t)(addr7 << 1) | 0u);
    if (i2c_wait_flag(I2C_SR1_ADDR) != 0) {
        return i2c_abort_write();
    }
    (void)I2C1->SR2;                       /* 读 SR2 清 ADDR */

    for (i = 0; i < len; i++) {
        if (i2c_wait_flag(I2C_SR1_TXE) != 0) {
            return i2c_abort_write();
        }
        I2C1->DR = buf[i];
    }

    if (i2c_wait_flag(I2C_SR1_BTF) != 0) {
        return i2c_abort_write();
    }
    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;
}
