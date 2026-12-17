/**
 * @file    main.c
 * @brief   程序入口：初始化板级外设后循环运行单圈计时循迹应用。
 */
#if defined(__CC_ARM)
/* Keil(ARMCC5) 在中文 GBK 环境下会把 UTF-8 中文注释误报为 #870-D */
#pragma diag_suppress 870
#endif

#include "board.h"
#include "app.h"

int main(void)
{
    board_init();
    app_init();
    for (;;) {
        app_tick();
    }
}
