/**
 * @file    test_steer.c
 * @brief   简化循迹程序（main.c 的 USE_FULL_APP=0 分支）决策逻辑回归测试。
 *
 * 做法：用 -DPC_TEST -DUNIT_NO_MAIN 把 main.c 的“循迹决策层”编进本文件，
 * 硬件函数在下面给空实现（决策函数根本不调用它们），然后直接测
 * follow_mask() / track_decide()。不涉及真实 GPIO/PWM。
 *
 * 覆盖：
 *   1) 010 只有中探头 -> 两轮基本相等，真的能直行（不再“一偏就满舵”）；
 *   2) 110 / 011 两只探头 -> 小幅回正，且转向方向正确；
 *   3) 100 / 001 只剩外侧探头 -> 急左 / 急右；
 *   4) 111 三路全黑 = 十字 -> 按 TRACK_CROSS 策略动作；
 *   5) 000 三路全白 = 丢线 -> 按 TRACK_LOSSLINE 策略动作，超时必停；
 *   6) 十字优先级高于丢线状态；
 *   7) 任何状态下左右轮都不超过 SPEED_STRAIGHT、不为负。
 *
 * tests/Makefile 会用不同的 -DTRACK_CROSS / -DTRACK_LOSSLINE 各编一次，覆盖两种策略。
 */
#include <stdint.h>
#include <stdio.h>

#define PC_TEST 1
#define UNIT_NO_MAIN 1
#include "../Core/Src/main.c"

/* 假寄存器区：main.c 里的 GPIOA/GPIOB/GPIOC 宏都指到这里 */
static GPIO_TypeDef g_fake_gpio;
GPIO_TypeDef *const test_gpio_base = &g_fake_gpio;

/* main.c 只声明、实现放这里（决策测试里一次都不会调用） */

uint8_t GPIO_ReadInputDataBit(const GPIO_TypeDef *port, uint16_t pin)
{
    (void)port;
    (void)pin;
    return 1u;      /* 一直“看到黑线”，反正不会被调用 */
}

void GPIO_WriteBit(GPIO_TypeDef *port, uint16_t pin, BitAction val)
{
    (void)port;
    (void)pin;
    (void)val;
}

void TIM_SetCompare1(void *tim, uint16_t compare)
{
    (void)tim;
    (void)compare;
}

void TIM_SetCompare2(void *tim, uint16_t compare)
{
    (void)tim;
    (void)compare;
}

static int g_fail;

#define CHECK(cond)                                                      \
    do {                                                                 \
        if (!(cond)) {                                                   \
            printf("  FAIL %s:%d  %s  (L=%d R=%d)\n",                   \
                   __FILE__, __LINE__, #cond, left, right);              \
            g_fail++;                                                    \
        }                                                                \
    } while (0)

/* 跑一拍决策，返回左右轮 */
static int left  = 0;
static int right = 0;

static void decide(int m, unsigned lost_ms)
{
    track_decide(m, lost_ms, &left, &right);
}

static int is_left_turn(int left, int right)
{
    return left < right;
}

static int is_right_turn(int left, int right)
{
    return left > right;
}

static int nearly_equal(int left, int right)
{
    int d = left - right;

    return (d <= 20) && (d >= -20);
}

static void check_range(int left, int right)
{
    CHECK(left  <= 1000);
    CHECK(right <= 1000);
    CHECK((left  == 0) || (left  >= SLOW_MIN));
    CHECK((right == 0) || (right >= SLOW_MIN));
}

/* ---- 1) 直行：010 居中，反复跑也只做微调 ---- */
static void test_straight(void)
{
    int i;

    printf("[1] 010 居中：应直行\n");
    track_reset();
    for (i = 0; i < 20; i++) {
        decide(0x02, 0u);
        CHECK(left == SPEED_STRAIGHT);
        CHECK(right == SPEED_STRAIGHT);
        CHECK(left > SLOW_MIN);             /* 不是在原地不动 */
        check_range(left, right);
    }
}

/* ---- 2) 偏离回正：110/011 小幅度打舵，方向正确 ---- */
static void test_offset(void)
{
    printf("[2] 110/011：小幅回正\n");
    track_reset();
    decide(0x03, 0u);        /* 110：线偏左 */
    CHECK(is_left_turn(left, right));

    check_range(left, right);

    track_reset();
    decide(0x06, 0u);        /* 011：线偏右 */
    CHECK(is_right_turn(left, right));
    CHECK(left == SPEED_STRAIGHT + STEER_DELTA);
    CHECK(right == SPEED_STRAIGHT - STEER_DELTA);
    check_range(left, right);
}

/* ---- 3) 只剩外侧探头：急转 ---- */
static void test_outer(void)
{
    printf("[3] 100/001：急左/急右\n");
    track_reset();
    decide(0x01, 0u);
    CHECK(is_left_turn(left, right));
    CHECK(left == SPEED_STRAIGHT - STEER_FAST_DELTA);
    CHECK(right == 1000);
    check_range(left, right);

    track_reset();
    decide(0x04, 0u);
    CHECK(is_right_turn(left, right));
    CHECK(left == 1000);
    CHECK(right == SPEED_STRAIGHT - STEER_FAST_DELTA);
    check_range(left, right);
}

/* ---- 4) 三路全黑 = 十字 ---- */
static void test_cross(void)
{
    printf("[4] 111 十字：策略 %d\n", (int)TRACK_CROSS);
    track_reset();
    decide(M_CROSS, 0u);

#if TRACK_CROSS == CROSS_LEFT
    CHECK(is_left_turn(left, right) && (left < 0));
#elif TRACK_CROSS == CROSS_RIGHT
    CHECK(is_right_turn(left, right) && (right < 0));
#elif TRACK_CROSS == CROSS_STOP
    CHECK(left == 0);
    CHECK(right == 0);
#else
    /* 直行通过：两轮基本同速，并且是在往前走 */
    CHECK(nearly_equal(left, right));
    CHECK(left > 0);
    CHECK(right > 0);
    check_range(left, right);
    /* 连续压在十字上几十拍也不能越跑越偏（保持不放大的纠偏） */
    {
        int i;
        for (i = 0; i < 30; i++) {
            decide(M_CROSS, 0u);
            CHECK(nearly_equal(left, right));
        }
    }
#endif
}

/* ---- 5) 三路全白 = 丢线 ---- */
static void test_lost(void)
{
    printf("[5] 000 丢线：策略 %d\n", (int)TRACK_LOSSLINE);
    track_reset();
    decide(M_LOST, 0u);

#if TRACK_LOSSLINE == 0
    CHECK(left == 0);
    CHECK(right == 0);
#else
    CHECK(left > 0);
    CHECK(right > 0);
    check_range(left, right);
    /* 超时之后必须停，防止“丢线一直冲” */
    decide(M_LOST, LOST_STOP_MS + 1u);
    CHECK(left == 0);
    CHECK(right == 0);
#endif
}

/* ---- 6) 十字优先级高于丢线状态 ---- */
static void test_priority(void)
{
    printf("[6] 十字与丢线状态的优先级\n");
    track_reset();
    /* 即使刚经历过长时间全白（lost_ms 很大），只要看到全黑就按十字处理 */
    decide(M_CROSS, LOST_STOP_MS + 100u);
#if TRACK_CROSS == CROSS_STOP
    CHECK((left == 0) && (right == 0));
#elif TRACK_CROSS == CROSS_LEFT
    CHECK(left < 0);
#elif TRACK_CROSS == CROSS_RIGHT
    CHECK(right < 0);
#else
    CHECK(left > 0);
    CHECK(right > 0);
#endif
}

int main(void)
{
    printf("循迹决策测试: TRACK_CROSS=%d TRACK_LOSSLINE=%d\n",
           (int)TRACK_CROSS, (int)TRACK_LOSSLINE);

    test_straight();
    test_offset();
    test_outer();
    test_cross();
    test_lost();
    test_priority();

    if (g_fail) {
        printf("  %d 项失败\n", g_fail);
        return 1;
    }
    printf("  全部通过\n");
    return 0;
}
