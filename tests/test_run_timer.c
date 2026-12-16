/**
 * @file    test_run_timer.c
 * @brief   单次计时器 PC 单测：启停、重复 start、停表冻结、millis 回绕。
 *
 * 编译（在 tests/ 下）：
 *   gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc \
 *       test_run_timer.c ../Core/Src/run_timer.c -o build/test_run_timer
 */
#include <stdint.h>
#include <stdio.h>

#include "run_timer.h"

static int s_checks;
static int s_fails;

static void check_impl(int ok, const char *expr, int line)
{
    s_checks++;
    if (!ok) {
        s_fails++;
        printf("FAIL %s:%d: %s\n", __FILE__, line, expr);
    }
}

#define CHECK(cond) check_impl((cond) != 0, #cond, __LINE__)

int main(void)
{
    /* 1) reset 之后：未启动、不运行、elapsed=0。 */
    run_timer_reset();
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(123u) == 0u);

    /* 2) 首次 start：记录起点，elapsed 从 0 起按差值增长。 */
    run_timer_start(1000u);
    CHECK(run_timer_is_running() == 1u);
    CHECK(run_timer_elapsed_ms(1000u) == 0u);
    CHECK(run_timer_elapsed_ms(1500u) == 500u);
    CHECK(run_timer_elapsed_ms(9999u) == 8999u);

    /* 3) 重复 start 不重开：起点仍是第一次的 1000。 */
    run_timer_start(5000u);
    CHECK(run_timer_is_running() == 1u);
    CHECK(run_timer_elapsed_ms(6000u) == 5000u);

    /* 4) stop 冻结终点；之后再读 elapsed 不随 now 变化。 */
    run_timer_stop(7000u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(7000u) == 6000u);
    CHECK(run_timer_elapsed_ms(50000u) == 6000u);

    /* 5) 未运行时 stop 无副作用，不会改掉已冻结的终点。 */
    run_timer_stop(60000u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(70000u) == 6000u);

    /* 6) 单次计时：停表后 start 不重开（要重新计时必须先 reset）。 */
    run_timer_start(80000u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(90000u) == 6000u);

    /* 7) reset 清空后重新 start 可以走一次新计时。 */
    run_timer_reset();
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(90000u) == 0u);
    run_timer_start(100u);
    CHECK(run_timer_elapsed_ms(350u) == 250u);
    run_timer_stop(400u);
    CHECK(run_timer_elapsed_ms(999u) == 300u);

    /* 8) 未启动就 stop：无副作用，elapsed 仍为 0。 */
    run_timer_reset();
    run_timer_stop(50u);
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(100u) == 0u);

    /* 9) millis 回绕：起点 0xFFFFFF00，now 越过 0 后差值仍然正确。 */
    run_timer_reset();
    run_timer_start(0xFFFFFF00u);
    CHECK(run_timer_elapsed_ms(0xFFFFFF00u) == 0u);
    CHECK(run_timer_elapsed_ms(0xFFFFFFFFu) == 0xFFu);
    CHECK(run_timer_elapsed_ms(0x00000100u) == 0x200u);
    run_timer_stop(0x00000100u);
    CHECK(run_timer_elapsed_ms(0x00000900u) == 0x200u);

    /* 10) 回绕后的正常 0 起点。 */
    run_timer_reset();
    run_timer_start(0xFFFFFFFEu);
    CHECK(run_timer_elapsed_ms(0x00000002u) == 4u);

    if (s_fails != 0) {
        printf("test_run_timer: %d/%d checks FAILED\n", s_fails, s_checks);
        return 1;
    }
    printf("test_run_timer: PASS (%d checks)\n", s_checks);
    return 0;
}