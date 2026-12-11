/**
 * @file    main.ce
 * @brief   简化版循迹调试程序 —— 所有逻辑都在这一个文件里，改参数只改顶部宏。
 *
 * 硬件接线（和这里不一致就只改下面第 1 节的宏，或改接线）：
 *   左轮电机：ENA=PA6(TIM3_CH1)  IN1=PB0  IN2=PB1
 *   右轮电机：ENB=PA7(TIM3_CH2)  IN3=PB10 IN4=PB11
 *   三路红外：左=PA1  中=PA2  右=PA3（模块 DO，看黑线时输出低电平）
 *   调试串口：PA9=TX PA10=RX 115200-8-N-1（可接 USB-TTL/串口助手看结果）
 *   板载 LED：PC2（低电平亮，作为“看到黑线”的指示）
 *
 * 程序行为：
 *   1. 上电先让两个轮子一起前进 2 秒（电机自检：能转说明供电/驱动/接线通）；
 *   2. 然后进入循迹循环：读三路红外（每拍连采几次抗干扰）-> 决策 -> 写 PWM；
 *   3. 同时串口打印 l/c/r（三路状态）和左右轮速度，方便对照“看到什么、车怎么动”。
 *
 * 循迹映射（策略集中在 track_decide()/follow_mask()，参数在第 2 节）：
 *   010 center only       -> equal wheel speed 650, straight
 *   110 / 011 paired bits -> small correction, about 390/910
 *   100 只剩最左 / 001 最右   -> 急左 / 急右
 *   111 三路全黑 = 十字      -> TRACK_CROSS：直行通过（默认）/ 原地左 / 原地右 / 停车
 *   000 三路全白 = 丢线      -> TRACK_LOSSLINE：停车（默认）/ 沿最后方向找线，超时停车
 *
 * The full lap-counting application is the production default.
 */
#if defined(__CC_ARM)
/* 本文件是 UTF-8 编码，中文只出现在注释和串口调试字符串里（字节原样发给串口，
 * 上位机按 UTF-8 打开即可）。Keil(ARMCC5) 在中文 Windows 的 GBK 区域环境下会把
 * 这些 UTF-8 字符串字节报成 #870-D “invalid multibyte character sequence”，
 * 属于误报，在这里显式关掉；gcc 测试构建不会看到这条 pragma。 */
#pragma diag_suppress 870
#endif

#ifndef USE_FULL_APP
#define USE_FULL_APP 1   /* Production firmware runs the full lap state machine. */
#endif

#if defined(PC_TEST)
#undef  USE_FULL_APP
#define USE_FULL_APP 0   /* Unit tests compile the standalone steering policy. */
#endif

/* 简化循迹器（第 5 节决策层 + 那套直接操作寄存器的硬件函数）只在两种情况下编译：
 *   - PC 单元测试（PC_TEST，上面已强制 USE_FULL_APP=0）
 *   - 固件显式选简化流程（USE_FULL_APP=0）
 * 默认的完整流程里 main() 只调 board_init/app_init/app_tick，这些函数一个都不引用；
 * 若照常编译，Keil 会报 9 条 #177-D “declared but never referenced”。 */
#if defined(PC_TEST) || !USE_FULL_APP
#define SIM_FOLLOWER 1
#else
#define SIM_FOLLOWER 0
#endif

#if defined(PC_TEST)
/* 编译 PC 测试：这一层不需要标准库头文件，下面用最小桩顶上 */
#include <stdint.h>
#else
/* 固件版：不论跑完整流程还是简化循迹，下面的“简化循迹”固件函数段和
 * USE_FULL_APP=0 分支都要用到标准库类型（GPIO_TypeDef/TIM3/SysTick…），
 * 所以必须先包含标准外设库头文件，再包含 board.h/app.h。 */
#include "stm32f10x.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_tim.h"
#include "stm32f10x_usart.h"
#if USE_FULL_APP
#include "board.h"
#include "app.h"
#endif
#endif

#ifdef PC_TEST
/* ---- PC 端单元测试的最小桩（tests/test_steer.c）----
 * 把上面那套标准库类型“顶替”掉，只留本文件真正写到的成员；
 * 真正会调到的硬件函数由测试文件提供（决策测试里其实一次都不调）。 */
#undef GPIOA
#undef GPIOB
#undef GPIOC
#undef TIM3
#undef SysTick
#undef ENABLE
#undef DISABLE
#undef Bit_RESET
#undef Bit_SET
#undef FunctionalState
#undef BitAction
#undef TIM_TypeDef
#undef GPIO_TypeDef
#undef GPIO_InitTypeDef
#undef TIM_TimeBaseInitTypeDef
#undef TIM_OCInitTypeDef
#undef TIM_OCPolarity_High
#undef TIM_OutputState_Enable
#undef TIM_OCPreload_Enable
#undef TIM_CounterMode_Up
#undef TIM_CKD_DIV1
#undef GPIO_Mode_AF_PP
#undef GPIO_Mode_IN_FLOATING
#undef GPIO_Mode_Out_PP
#undef GPIO_Speed_50MHz
#undef RCC_APB2Periph_USART1
#undef RCC_APB1Periph_TIM3
#undef USART1
#undef RESET
#undef SET

typedef struct
{
    volatile uint32_t reserved[8];
} GPIO_TypeDef;

typedef struct
{
    volatile uint32_t reserved[8];
} TIM_TypeDef;

typedef enum
{
    Bit_RESET = 0,
    Bit_SET   = 1
} BitAction;

typedef enum
{
    DISABLE = 0,
    ENABLE  = 1
} FunctionalState;

/* 端口宏要能取到“地址”：测试文件里给出这块假寄存器 */
extern GPIO_TypeDef *const test_gpio_base;

#define GPIOA               (test_gpio_base)
#define GPIOB               (test_gpio_base)
#define GPIOC               (test_gpio_base)

/* 本文件用到的硬件函数：PC 上只声明，实现放在测试文件（决策测试不会调） */
uint8_t GPIO_ReadInputDataBit(const GPIO_TypeDef *port, uint16_t pin);
void    GPIO_WriteBit(GPIO_TypeDef *port, uint16_t pin, BitAction val);
void    TIM_SetCompare1(void *tim, uint16_t compare);
void    TIM_SetCompare2(void *tim, uint16_t compare);

#if defined(__GNUC__)
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#endif
#endif /* PC_TEST */

/* ===================== 1. 接线（按实际接线改这里） ===================== */
#define IR_L_PORT       GPIOA
#define IR_L_PIN        GPIO_Pin_1      /* 左红外 DO -> PA1 */
#define IR_C_PORT       GPIOA
#define IR_C_PIN        GPIO_Pin_2      /* 中红外 DO -> PA2 */
#define IR_R_PORT       GPIOA
#define IR_R_PIN        GPIO_Pin_3      /* 右红外 DO -> PA3 */

#define MOT_L_EN_PIN    GPIO_Pin_6      /* PA6 = TIM3_CH1 左轮 PWM */
#define MOT_R_EN_PIN    GPIO_Pin_7      /* PA7 = TIM3_CH2 右轮 PWM */
#define MOT_L_IN1_PORT  GPIOB
#define MOT_L_IN1_PIN   GPIO_Pin_0      /* IN1 -> PB0 */
#define MOT_L_IN2_PORT  GPIOB
#define MOT_L_IN2_PIN   GPIO_Pin_1      /* IN2 -> PB1 */
#define MOT_R_IN1_PORT  GPIOB
#define MOT_R_IN1_PIN   GPIO_Pin_10     /* IN3 -> PB10 */
#define MOT_R_IN2_PORT  GPIOB
#define MOT_R_IN2_PIN   GPIO_Pin_11     /* IN4 -> PB11 */

#define LED_PORT        GPIOC
#define LED_PIN         GPIO_Pin_2      /* 板载 LED1，低电平亮 */

/* ===================== 2. 参数（只改这里就能调车） ===================== */
#define IR_BLACK_LEVEL  0     /* 看到黑线时 DO 的电平：0=低电平（常见），1=高电平 */
#define SPEED_STRAIGHT  650   /* 直行速度：0~1000，650=65%（太小两轮都推不动） */
#define STEER_DELTA     260   /* Paired sensors: 650 base produces 390/910. */
#define STEER_FAST_DELTA 380  /* 急弯差速：只剩最外侧探头时用，比 STEER_DELTA 大 */
#define SLOW_MIN        250   /* 转弯时慢轮下限，避免慢轮堵转不走 */
#define MOT_TRIM_R      0     /* 直行往右偏就填负值(如 -60)，往左偏填正值 */
#define MOT_L_SIGN      1     /* 左轮方向：正=前进；若前进变后退改成 -1 */
#define MOT_R_SIGN      1     /* 右轮方向：装反了就改 -1，不要换线 */
#define POWER_TEST_MS   2000  /* 上电电机自检时间（ms），0=关闭自检 */
#define POWER_TEST_SPEED 400  /* 自检速度 0~1000 */
#define PRINT_MS        300   /* 串口打印间隔（ms） */
#define LOOP_MS         10    /* 循迹循环周期（ms） */

/* 三路黑线状态，L=左PA1 C=中PA2 R=右PA3；十字（111）单独处理：
 *   L C R     含义                      动作（左轮, 右轮）
 *   0 1 0     居中                      直行
 *   1 1 0     线路偏到左侧两只探头下    左慢右快，轻微左转
 *   0 1 1     线路偏到右侧两只探头下    左快右慢，轻微右转
 *   1 0 0     线路只剩最左探头          左慢右快，急左转
 *   0 0 1     线路只剩最右探头          左快右慢，急右转
 *   1 1 1     三路全黑 = 十字           十字逻辑（见 TRACK_CROSS，默认直行通过）
 *   0 0 0     三路全白 = 丢线           丢线逻辑（见 TRACK_LOSSLINE，默认停）
 * 注意左边是“线在左”，所以 L 有效时左轮慢、右轮快；右边同理反过来。 */
#define M_CROSS         0x07  /* 三路全黑：压上十字胶带 */
#define M_LOST          0x00  /* 三路全白：丢线 */

/* ---- 三路全黑（十字）策略：0=直行通过 1=原地左转 2=原地右转 3=停车 ---- */
#define CROSS_STRAIGHT  0
#define CROSS_LEFT      1
#define CROSS_RIGHT     2
#define CROSS_STOP      3
#ifndef TRACK_CROSS
#define TRACK_CROSS     CROSS_STRAIGHT  /* 用 define 覆盖即可（gcc -DTRACK_CROSS=... 时也能进 PC 测试） */
#endif
#define CROSS_SPIN_MS   350   /* 原地左/右转 90° 的时长（ms），必须按实际车速标定 */

/* 十字直行方式：1=沿用循迹环（最后误差）保持方向，纠偏能力还在；
 *               0=纯开环两轮同速（左右电机本身有差异时会跑歪，不推荐） */
#define CROSS_KEEP_LOOP 1

/* ---- 三路全白（丢线）策略：0=停车 1=直行找线（超过 LOST_STOP_MS 仍未找回线则停车） ---- */
#ifndef TRACK_LOSSLINE
#define TRACK_LOSSLINE  0               /* 想让它丢线后直行找线就改成 1 */
#endif
#define LOST_STOP_MS    1500  /* 丢线直行找线的最长时间（ms），超时停车；仅 TRACK_LOSSLINE=1 有效 */

/* ---- 循迹 PD（Q8 定点，系数/256=真实增益），在 STEER_DELTA 之外再加一点“提前量” ---- */
#define TRACK_KP        800   /* Kp≈3.1，按 10ms 周期采样 */
#define TRACK_KD        300   /* Kd≈1.2，抑制过冲；车抖就减小，切弯钝就加大 Kp */
#define TRACK_DERR_LIM  40    /* 单拍误差变化限幅，滤掉探头边缘抖动 */

/* ---- 采样：每个控制周期连续读几次红外，避免“眉毛”状瞬时闪烁误判成十字 ---- */
#define RESAMPLE_N      3     /* 每拍采样次数（3 次约 300us 内完成） */
#define RESAMPLE_US     100   /* 相邻两次采样间隔（us） */

/* ===================== 5. 循迹决策（纯逻辑，PC 可测） =====================
 * 输入三路黑线状态，输出左右轮速度。所有“哪种状态怎么走”的策略都集中在这里，
 * 主循环只负责采样、下发、打印。这段在 PC 上也能单独编译测试。
 */

#if SIM_FOLLOWER

/* 循迹环状态：沿“最后看到的方向”平滑纠偏，处理 110/011/010 这类过渡状态 */
static int  s_dir_last;     /* 最近一次看到线的方向：-1 线在右，0 居中，+1 线在左 */
static int  s_err_prev;     /* 上一拍误差，供 PD 微分项使用 */

/* 减速：v 只降不升（比例缩放），避免某一侧被加速到超调 */
static int clamp_v(int v)
{
    if (v > 1000) { v = 1000; }
    if (v < SLOW_MIN)       { v = SLOW_MIN; }
    return v;
}

/* 打转向量：正值 = 左转（左轮慢、右轮快），负值 = 右转 */
static void steer(int delta, int *left, int *right)
{
    *left  = clamp_v(SPEED_STRAIGHT - delta);
    *right = clamp_v(SPEED_STRAIGHT + delta);
}

/** 巡线纠偏：由三路状态算误差(-100..100)，再按 PD 得到转向量。 */
static void follow_mask(int m, int *left, int *right)
{
    if (m == 0x02) {
        *left = SPEED_STRAIGHT;
        *right = SPEED_STRAIGHT;
        return;
    }
    if (m == 0x03) {
        steer(STEER_DELTA, left, right);
        return;
    }
    if (m == 0x06) {
        steer(-STEER_DELTA, left, right);
        return;
    }
    if (m == 0x05) {
        /* 左右黑、中间白 = 居中/跨线间隙：必须直行。
         * 不能落到下面的 l&&r 分支（那里按“线偏左/偏右 ±15”打舵），
         * 更不能落到 if(l) 的 +100（满舵左转）。 */
        *left = SPEED_STRAIGHT;
        *right = SPEED_STRAIGHT;
        return;
    }
    if (m == 0x01) {
        steer(STEER_FAST_DELTA, left, right);
        return;
    }
    if (m == 0x04) {
        steer(-STEER_FAST_DELTA, left, right);
        return;
    }

    int l = m & 1;
    int c = (m >> 1) & 1;
    int r = (m >> 2) & 1;
    int e;      /* 误差：>0 线在左，需要左转 */
    int d;
    int delta;

    if (l && r) {
        /* 110/011：两只探头同时压线，哪边在路上是确定的，不用猜 */
        e = (m & 0x02) ? 15 : -15;      /* 110 -> 线偏左；011 -> 线偏右 */
    } else if (l) {
        e = 100;                        /* 100：只剩最左探头，急左转 */
    } else if (r) {
        e = -100;                       /* 001：只剩最右探头，急右转 */
    } else if (c) {
        /* 010：中线正好在中探头下。上一拍偏左就轻微回正，偏右同理 */
        e = (s_dir_last > 0) ? 30 : ((s_dir_last < 0) ? -30 : 0);
    } else {
        e = 0;                          /* 0x07 不会走到这里（十字单独处理） */
    }

    if (l && !r) {
        s_dir_last = 1;                 /* 线在左，记下来给下一拍 010 回正用 */
    } else if (r && !l) {
        s_dir_last = -1;
    }

    d = e - s_err_prev;
    if (d >  TRACK_DERR_LIM) { d =  TRACK_DERR_LIM; }
    if (d < -TRACK_DERR_LIM) { d = -TRACK_DERR_LIM; }
    s_err_prev = e;

    delta = (e * TRACK_KP + d * TRACK_KD) / 256;

    /* 基础纠偏差速 + PD 修正，限制在 [-STEER_FAST_DELTA, +STEER_FAST_DELTA]。
     * 注意：这里不能再加一个固定偏置，否则车“看到线就必然打舵”，
     * 直线段会一直往一边甩（这就是以前“能转弯、却不能直行”的根因）。
     * 居中(e=0)时 delta=0，两轮同速直行；只有真有偏差才给差速。 */
    if (e > 0) {
        delta += STEER_DELTA;
    } else if (e < 0) {
        delta -= STEER_DELTA;
    }
    if (delta >  STEER_FAST_DELTA) { delta =  STEER_FAST_DELTA; }
    if (delta < -STEER_FAST_DELTA) { delta = -STEER_FAST_DELTA; }
    steer(delta, left, right);
}

/** 原地转（与循迹差速不同：一侧倒车，转得更快、半径更小）。 */
static void spin(int dir, int *left, int *right)
{
    *left  = (dir > 0) ? -SPEED_STRAIGHT : SPEED_STRAIGHT;
    *right = (dir > 0) ? SPEED_STRAIGHT : -SPEED_STRAIGHT;
}

/**
 * 一个控制周期的循迹决策。
 * @param m      三路状态（bit0=L bit1=C bit2=R，1=黑线）
 * @param lost_ms 连续全白的时长（ms），主循环维护
 * @param left/right 输出左右轮速度
 * 优先级：十字 > 丢线 > 正常循迹。
 */
static void track_decide(int m, unsigned lost_ms, int *left, int *right)
{
    static unsigned s_cross_ms;     /* 本次已在十字上的持续时间（主循环每 LOOP_MS 记一次） */

    if (m == M_CROSS) {
        /* 三路全黑 = 十字 */
        s_cross_ms += (unsigned)LOOP_MS;
        if (TRACK_CROSS == CROSS_LEFT) {
            /* 原地左转：只转 CROSS_SPIN_MS，转完就停（退出十字前保持停车，避免原地打转） */
            if (s_cross_ms <= CROSS_SPIN_MS) {
                spin(+1, left, right);
            } else {
                *left = 0;
                *right = 0;
            }
        } else if (TRACK_CROSS == CROSS_RIGHT) {
            if (s_cross_ms <= CROSS_SPIN_MS) {
                spin(-1, left, right);
            } else {
                *left = 0;
                *right = 0;
            }
        } else if (TRACK_CROSS == CROSS_STOP) {
            *left = 0;
            *right = 0;                               /* 停车 */
        } else {
            if (CROSS_KEEP_LOOP) {
                follow_mask(0x02, left, right);       /* 按“居中”跑循迹环，方向保持不变 */
            } else {
                *left  = SPEED_STRAIGHT;              /* 纯开环直行 */
                *right = SPEED_STRAIGHT;
            }
        }
        return;
    }
    s_cross_ms = 0;                 /* 离开十字，计数复位，下次十字重新计 */

    if (m == M_LOST) {
        /* 三路全白 = 丢线 */
        if (TRACK_LOSSLINE && (lost_ms < LOST_STOP_MS)) {
            if (CROSS_KEEP_LOOP) {
                follow_mask(0x02, left, right);       /* 沿最后的误差给一点纠偏，慢慢找线 */
            } else {
                *left  = SPEED_STRAIGHT;
                *right = SPEED_STRAIGHT;
            }
        } else {
            *left = 0;
            *right = 0;                               /* 停车等找回线（或丢线超时） */
        }
        return;
    }

    follow_mask(m, left, right);                       /* 有探头看到线：正常纠偏 */
}

/** 循迹状态复位：测试切换/上电时调用，避免沿用上一段的误差做微分。 */
static void track_reset(void)
{
    /* 主循环上电/重新开始时调用；十字计时在 track_decide 内部按“离开十字”自动复位 */
    s_dir_last = 0;
    s_err_prev = 0;
}

#endif /* SIM_FOLLOWER */

#if !defined(PC_TEST) && SIM_FOLLOWER

/* ===================== 3. 小工具 / 4. 电机驱动 ===================== */
/* 电机驱动层放在第 4 节稍后，但下面的函数要用，先给声明（Keil 不认隐式声明，会当链接错误） */
static void motor_set(int left, int right);
static void dir_write(int left_fwd, int right_fwd);
static void tick_relatch(void);

/* 当前下发给两轮的有符号速度（<0 = 该轮倒车），gpio_resync 靠它恢复方向脚 */
static int s_left_now;
static int s_right_now;

/**
 * 精确 1ms 延时：用 SysTick 计数（72MHz 时钟，重装 72000 次 = 1ms），
 * 不开中断，只轮询 COUNTFLAG，简单且不依赖 board.c。
 */
static void delay_ms(uint32_t ms)
{
#ifdef PC_TEST
    (void)ms;                               /* PC 测试不跑主循环 */
    return;
#else
    SysTick->LOAD = 72000u - 1u;
    SysTick->VAL  = 0;
    SysTick->CTRL = 0x05u;                 /* CLKSOURCE=HCLK, ENABLE=1, 不开中断 */

    while (ms) {
        while ((SysTick->CTRL & (1u << 16)) == 0u) {
            /* 等一次 1ms 计数溢出 */
        }
        ms--;
    }
    SysTick->CTRL = 0u;
    tick_relatch();                         /* delay 期间 CYCCNT 停了，跳过这段差值 */
#endif
}

/* ===================== 4. 电机驱动 =====================
 * 每轮一个 H 桥：方向靠 IN1/IN2 两条线，速度靠 ENA/ENB 的 PWM 占空比。
 * 速度参数是“千分比”风格的 0~1000，直接当比较值写进 TIM3 的 CCR（ARR=7199 时
 * 1000/7200 ≈ 14% 占空比，这是给 12V 电池 + L298N 压降留的余量，别以为满速）。
 */
/**
 * 一路电机的方向判定。
 * sign 是“该轮正转到底接反了没有”：MOT_L_SIGN/MOT_R_SIGN 写 -1 就是不换线、直接把正反转过来。
 * 返回 1 表示 D 端置高（IN1=1, IN2=0）。
 */
static int motor_dir(int sign, int v)
{
    int fwd = (v > 0) ? 1 : 0;

    if (sign < 0) {
        fwd = !fwd;
    }
    return fwd;
}

/** 下发两轮速度：left/right 带符号（>0 = 前进），单位 0~1000。 */
static void motor_set(int left, int right)
{
    int lf = motor_dir(MOT_L_SIGN, left);
    int rf = motor_dir(MOT_R_SIGN, right);
    int lp = (left  < 0) ? -left  : left;
    int rp = (right < 0) ? -right : right;

    s_left_now  = left;
    s_right_now = right;

    /* 方向脚：D 端置高 = 该方向；速度为 0 时两线都静默 */
    dir_write(lf, rf);

    /* 速度：0~1000 直接当 CCR；MOT_TRIM_R 用来补左右电机 / 电池不对称造成的直行跑偏 */
    lp = lp * (1000 + 0) / 1000;
    rp = rp * (1000 + MOT_TRIM_R) / 1000;
    if (lp > 1000) { lp = 1000; }
    if (rp > 1000) { rp = 1000; }

    TIM_SetCompare1(TIM3, (uint16_t)lp);
    TIM_SetCompare2(TIM3, (uint16_t)rp);
}

static void uart_init(void)
{
    GPIO_InitTypeDef  g;
    USART_InitTypeDef u;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    g.GPIO_Pin   = GPIO_Pin_9;              /* PA9 = TX */
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &g);

    g.GPIO_Pin   = GPIO_Pin_10;             /* PA10 = RX */
    g.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &g);

    u.USART_BaudRate            = 115200;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;

    USART_Init(USART1, &u);
    USART_Cmd(USART1, ENABLE);
}

static void uart_char(char c)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {
        /* 等发送寄存器空 */
    }
    USART_SendData(USART1, (uint16_t)c);
}

static void print_str(const char *s)
{
    while (*s) {
        uart_char(*s++);
    }
}

static void print_int(int v)
{
    char     b[12];
    int      n = 0;
    unsigned u = (v < 0) ? (unsigned)(-v) : (unsigned)v;

    if (v < 0) {
        uart_char('-');
    }
    do {
        b[n++] = (char)('0' + (u % 10u));
        u /= 10u;
    } while (u && (n < 12));
    while (n) {
        uart_char(b[--n]);
    }
}

/* ===================== 4.2 红外：读三路（1=看到黑线） ===================== */
static int ir_black(GPIO_TypeDef *port, uint16_t pin)
{
    return (GPIO_ReadInputDataBit(port, pin) == (BitAction)IR_BLACK_LEVEL) ? 1 : 0;
}

/* 三路采样，m 的位定义：bit0=L bit1=C bit2=R，1=看到黑线 */
static int ir_read(int *l, int *c, int *r)
{
    *l = ir_black(IR_L_PORT, IR_L_PIN);
    *c = ir_black(IR_C_PORT, IR_C_PIN);
    *r = ir_black(IR_R_PORT, IR_R_PIN);
    return (*l << 0) | (*c << 1) | (*r << 2);
}

/* ===================== 4.3 时间：us 计时（DWT 周期计数器） =====================
 * 用 Cortex-M3 的 DWT->CYCCNT 累加 72MHz 时钟，得到不受 SysTick 影响的 us 时间戳，
 * 主循环里“每 RESAMPLE_US 再采一次”就靠它。delay_ms() 结束时要把计数补回来，
 * 否则 stop 期间的时间会被丢掉，tick 会变慢。
 */
#define TICK_RCC_MASK   (RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | \
                         RCC_APB2Periph_GPIOC | RCC_APB2Periph_USART1)

static uint32_t s_tick_last;    /* 上次中断前的 CYCCNT */
static uint32_t s_tick_acc;     /* 已累计的周期数 */
static uint32_t s_tick_rcc;     /* 本模块用到的 APB2 外设（重挂时钟时复位） */

/* 这份 CMSIS 3 的 core_cm3.h 里没有 DWT 结构体，只有 CoreDebug，所以自己定义。
 * Cortex-M3 的 DWT 基址固定 0xE0001000：偏移 0x00 = CTRL（bit0 = CYCCNTENA），
 * 偏移 0x04 = CYCCNT。用 volatile 指针直接读写。 */
#define DWT_BASE_ADDR   ((volatile uint32_t *)0xE0001000u)
#define DWT_REG_CTRL    (DWT_BASE_ADDR[0])
#define DWT_REG_CYCCNT  (DWT_BASE_ADDR[1])

static void tick_init(void)
{
    s_tick_rcc |= TICK_RCC_MASK;

    /* TPIU/调试未使能时 DWT 的计数器是冻结的，必须先开 TRCENA，再开 CYCCNTENA */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT_REG_CTRL     |= 1u;
    DWT_REG_CYCCNT    = 0;

    s_tick_last = 0;
    s_tick_acc  = 0;
}

/** 复制一份 CYCCNT 到累加器（RCC 复位、delay_ms 之后调用，跳过那段不可信的差值）。 */
static void tick_relatch(void)
{
    s_tick_last = DWT_REG_CYCCNT;
}

/** 返回程序启动以来的微秒数（72MHz，约 59 分钟回绕一次）。 */
static uint32_t tick_us(void)
{
    uint32_t now = DWT_REG_CYCCNT;
    uint32_t d   = now - s_tick_last;

    s_tick_last = now;
    s_tick_acc += d;
    return s_tick_acc / 72u;
}

/* ===================== 4.4 方向脚重挂 =====================
 * 循迹时每拍把 IN1~IN4 重写一遍并重新挂回 GPIO 输出：保证方向脚的任何意外
 * （比如别的模块重初始化了 GPIO、或上电瞬间的浮空）下一拍就被纠正回来。
 * 只在端口模式真的被改掉时才做 RCC 复位——RCC 复位会停掉 TIM3 的 PWM，
 * 所以复位后必须把 PWM 重新配置一遍，代价不小，不能每拍都做。
 */
static void gpio_init(void);
static void pwm_init(void);
static void uart_init(void);
static void tick_init(void);
static void hw_init(void);

/** 按给定方向重写四根方向脚（1=该轮 D 端，0=反向），不动 PWM。 */
static void dir_write(int left_fwd, int right_fwd)
{
    GPIO_WriteBit(MOT_L_IN1_PORT, MOT_L_IN1_PIN, (BitAction)(left_fwd ? 1 : 0));
    GPIO_WriteBit(MOT_L_IN2_PORT, MOT_L_IN2_PIN, (BitAction)(left_fwd ? 0 : 1));
    GPIO_WriteBit(MOT_R_IN1_PORT, MOT_R_IN1_PIN, (BitAction)(right_fwd ? 1 : 0));
    GPIO_WriteBit(MOT_R_IN2_PORT, MOT_R_IN2_PIN, (BitAction)(right_fwd ? 0 : 1));
}

/** PB 的某个引脚当前是不是推挽输出（CR 寄存器 Mode=10b，即 0x2）。 */
static int pb_is_output_pp(uint16_t pin)
{
    uint32_t shift;
    uint32_t reg;

    switch (pin) {
    case GPIO_Pin_0:  shift = 0;  reg = GPIOB->CRL; break;
    case GPIO_Pin_1:  shift = 4;  reg = GPIOB->CRL; break;
    case GPIO_Pin_10: shift = 8;  reg = GPIOB->CRH; break;
    case GPIO_Pin_11: shift = 12; reg = GPIOB->CRH; break;
    default:          return 1;   /* 不认识的脚不参与检查 */
    }
    return ((reg >> shift) & 0x3u) == 0x2u;
}

/** 四根方向脚是否仍然是推挽输出。 */
static int dir_pins_ok(void)
{
    return pb_is_output_pp(MOT_L_IN1_PIN) && pb_is_output_pp(MOT_L_IN2_PIN) &&
           pb_is_output_pp(MOT_R_IN1_PIN) && pb_is_output_pp(MOT_R_IN2_PIN);
}

/**
 * 每拍调用的自愈：方向脚被别的模块改成输入/复用、或 PA6/PA7 的复用被关掉时，
 * 做一次 RCC 重挂 + 全部重新初始化，再把当前速度写回去。
 * 正常情况下只做一次 GPIO_WriteBit（几十个周期），不影响 10ms 的控制周期。
 */
static void gpio_resync(void)
{
    dir_write(s_left_now >= 0, s_right_now >= 0);

    if (dir_pins_ok()) {
        return;                                     /* 正常，什么都不用做 */
    }

    /* 端口被改坏：重挂 GPIOA/B/C 和 USART1 的时钟，再整套重新初始化 */
    RCC_APB2PeriphResetCmd(s_tick_rcc, ENABLE);
    RCC_APB2PeriphResetCmd(s_tick_rcc, DISABLE);
    tick_relatch();                                 /* 复位不影响 CYCCNT，跳一次差值更稳 */

    hw_init();
    motor_set(s_left_now, s_right_now);
}

/* ===================== 6. 初始化：GPIO / PWM ===================== */
/**
 * 一次性把所有外设重新初始化（GPIO / PWM / 串口）。
 * 上电时用一次，gpio_resync() 发现端口被改坏时也用它自愈。
 */
static void hw_init(void)
{
    gpio_init();
    pwm_init();
    tick_init();
    uart_init();
}

static void gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC, ENABLE);

    /* 三路红外：上拉输入（模块 DO 是推挽输出，上拉不影响读取） */
    g.GPIO_Mode  = GPIO_Mode_IPU;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Pin   = IR_L_PIN;
    GPIO_Init(IR_L_PORT, &g);
    g.GPIO_Pin   = IR_C_PIN;
    GPIO_Init(IR_C_PORT, &g);
    g.GPIO_Pin   = IR_R_PIN;
    GPIO_Init(IR_R_PORT, &g);

    /* 电机方向脚：推挽输出，初始全低（不转） */
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin  = MOT_L_IN1_PIN | MOT_L_IN2_PIN;
    GPIO_Init(GPIOB, &g);
    g.GPIO_Pin  = MOT_R_IN1_PIN | MOT_R_IN2_PIN;
    GPIO_Init(GPIOB, &g);

    /* LED：推挽输出，先熄灭（高电平灭） */
    g.GPIO_Pin = LED_PIN;
    GPIO_Init(LED_PORT, &g);
    GPIO_WriteBit(LED_PORT, LED_PIN, Bit_SET);

    /* PA6/PA7：复用推挽，交给 TIM3 输出 PWM */
    g.GPIO_Mode = GPIO_Mode_AF_PP;
    g.GPIO_Pin  = MOT_L_EN_PIN | MOT_R_EN_PIN;
    GPIO_Init(GPIOA, &g);
}

static void pwm_init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef       oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    tb.TIM_Prescaler         = 0;
    tb.TIM_Period            = 7199;            /* 72MHz/7200 = 10kHz PWM */
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM3, &oc);                     /* CH1 -> PA6 左轮 */
    TIM_OC2Init(TIM3, &oc);                     /* CH2 -> PA7 右轮 */
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_OC2PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}

#endif /* !PC_TEST && SIM_FOLLOWER */


/* ===================== 7. 主程序 ===================== */
#ifndef UNIT_NO_MAIN                         /* PC 测试只链接决策层，不编自己的 main */
int main(void)
{
#if USE_FULL_APP
    /* 完整流程：5s蜂鸣延时 -> 正向2圈 -> 掉头 -> 逆时针2圈 -> 起点停(5cm) */
    board_init();
    app_init();
    for (;;) {
        app_tick();
    }
#else
    int      l, c, r;
    int      m;                     /* 本拍三路状态位：bit0=L bit1=C bit2=R */
    int      pe;                    /* 本拍多次采样的“或”结果，用于找线计时 */
    int      left, right;
    unsigned cnt     = 0;
    unsigned lost_ms = 0;           /* 连续全白时长，主循环维护 */
    unsigned t0;
    unsigned k;

    /* ---- 初始化 ---- */
    hw_init();
    motor_set(0, 0);

    print_str("\r\n== 简化循迹调试程序 ==\r\n");
    print_str("左轮: ENA=PA6 IN1=PB0 IN2=PB1  右轮: ENB=PA7 IN3=PB10 IN4=PB11\r\n");
    print_str("红外: 左=PA1 中=PA2 右=PA3 ，看到黑线=1\r\n");

    /* ---- 上电接线自检：分相驱动，哪个通道没接好一眼可见 ---- */
    print_str("接线自检开始（每个动作 "); print_int(POWER_TEST_MS); print_str(" ms）\r\n");
    print_str("1) 两轮前进\r\n");
    motor_set(POWER_TEST_SPEED, POWER_TEST_SPEED);
    delay_ms(POWER_TEST_MS);
    motor_set(0, 0); delay_ms(400);
    print_str("2) 只左轮前进（查 ENA=PA6 / IN1=PB0 / IN2=PB1 / OUT1-OUT2）\r\n");
    motor_set(POWER_TEST_SPEED, 0);
    delay_ms(POWER_TEST_MS);
    motor_set(0, 0); delay_ms(400);
    print_str("3) 只右轮前进（查 ENB=PA7 / IN3=PB10 / IN4=PB11 / OUT3-OUT4）\r\n");
    motor_set(0, POWER_TEST_SPEED);
    delay_ms(POWER_TEST_MS);
    motor_set(0, 0); delay_ms(400);
    print_str("4) 两轮后退（方向反了就改 MOT_L_SIGN / MOT_R_SIGN）\r\n");
    motor_set(-POWER_TEST_SPEED, -POWER_TEST_SPEED);
    delay_ms(POWER_TEST_MS);
    motor_set(0, 0); delay_ms(400);
    print_str("自检结束。哪一步不动，就查那一路的 ENA/ENB、IN、OUT 与 12V/共地。\r\n");

    /* ---- 循迹循环 ---- */
    track_reset();                  /* 自检期间没在循迹，误差历史清零 */
    lost_ms = 0;
    for (;;) {
        /* 连续采样：一次循环内读 RESAMPLE_N 次、间隔约 RESAMPLE_US 微秒，
         * 红外的“眉毛”状瞬时闪烁会被滤掉，但一段黑线（>1ms）不会丢。
         * 判定用“或”：任一次看到过黑线就算这一拍看到线。 */
        t0 = tick_us();
        m  = ir_read(&l, &c, &r);
        pe = m;
        for (k = 0; k < RESAMPLE_N; k++) {
            unsigned delay_until = t0 + (k + 1u) * RESAMPLE_US;

            while ((int)(tick_us() - delay_until) < 0) {
                /* 空转到下一个采样点 */
            }
            pe |= ir_read(&l, &c, &r);
        }
        m = pe;                 /* 或结果才算“这一拍看到了线” */

        if (m == M_LOST) {
            lost_ms += LOOP_MS;     /* 全白开始计时；任何一路看到线就清零 */
        } else {
            lost_ms = 0;
        }

        track_decide(m, lost_ms, &left, &right);
        motor_set(left, right);

        /* LED：任意一路看到黑线就亮（低电平亮） */
        GPIO_WriteBit(LED_PORT, LED_PIN, (m != M_LOST) ? Bit_RESET : Bit_SET);

        /* 串口打印：每 PRINT_MS 一行，方便对照 */
        if (++cnt >= (unsigned)(PRINT_MS / LOOP_MS)) {
            cnt = 0;
            print_str("l=");
            print_int(l);
            print_str(" c=");
            print_int(c);
            print_str(" r=");
            print_int(r);
            print_str(" m=");
            print_int(m);
            print_str("  L=");
            print_int(left);
            print_str(" R=");
            print_int(right);
            print_str("\r\n");
        }

        gpio_resync();
        delay_ms(LOOP_MS);
    }
#endif
}
#endif /* UNIT_NO_MAIN */
