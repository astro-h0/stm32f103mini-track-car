/**
 * @file    selftest.c
 * @brief   电机 + 红外模块自检：不跑状态机、不看场地，直接让电机按固定节拍转，
 *          同时把三路红外原始电平、mask、电池电压打到串口。
 *
 * 目的：把“软件/接线/模块坏”分开排查。
 *   - 电机各相位都能转、方向一致 -> 电机、L298N、PWM、方向脚、共地都没问题；
 *   - 红外黑/白位能看到变化        -> 模块供电、DO 极性正常；
 *   - 哪一项不动，就只看那一项的接线。
 *
 * 周期 8 秒（循环）：
 *   0.0~1.0s  滑行（准备，给串口一行提示）
 *   1.0~2.0s  左轮正转（右轮滑行）  -> 看左轮、左电机线序
 *   2.0~3.0s  右轮正转（左轮滑行）  -> 看右轮、右电机线序
 *   3.0~4.0s  两轮同时正转          -> 车应向前，若一个轮反了就是该电机两根线对调
 *   4.0~5.0s  两轮同时反转          -> 车应后退
 *   5.0~6.0s  两轮抱死
 *   6.0~8.0s  滑行（可在此期间把探头挨个放到黑线上测红外）
 *
 * 注意：上电前把车轮架空，或用手扶住车，避免 3~5s 时车自己跑走。
 */
#include "selftest.h"
#include "config.h"
#include "board.h"
#include "motor.h"
#include "ir_sensor.h"

/* 当前处于电机相（0..5）：此时输出的是真 PWM，可以量 PA6/PA7 和 L298N 输出 */
static int s_motor_phase;

/* 自检用占空比：约 37% 满速，轮子悬空时能看清转向，落地也不至于窜太快 */
#define TEST_DUTY   450

/* 打印节拍 250ms：既能看清红外跳变，又不会刷屏太快 */
#define PRINT_MS    250u

/** 当前相位名，仅用于串口打印，方便对照上面 8 秒表。 */
static const char *phase_name(uint32_t t)
{
    if (t < 1000u) {
        return "COAST";
    }
    if (t < 2000u) {
        return "L-FWD";
    }
    if (t < 3000u) {
        return "R-FWD";
    }
    if (t < 4000u) {
        return "B-FWD";
    }
    if (t < 5000u) {
        return "B-REV";
    }
    if (t < 6000u) {
        return "BRAKE";
    }
    return "COAST";
}

void selftest_run(void)
{
    uint32_t t0    = millis();   /* 测试起点 */
    uint32_t next  = t0;         /* 下一次打印时刻 */
    uint32_t last_ph = 0xFFFFFFFFu;  /* 上一次的相位序号，只在变化时动电机 */

    for (;;) {
        uint32_t now = millis();
        uint32_t t   = now - t0;
        uint32_t ph  = t % 8000u;       /* 8 秒循环 */
        uint32_t idx = ph / 1000u;      /* 0..7 的阶段号 */

        /* ---- 电机动作：只在进入新阶段时下发，避免每 5ms 重复写寄存器 ---- */
        if (idx != last_ph) {
            last_ph = idx;
            s_motor_phase = (idx <= 5u) ? 1 : 0;      /* 6、7 滑行，电机不出力 */
            switch (idx) {
            case 0:  motor_coast();               break;  /* 滑行 */
            case 1:  motor_set(TEST_DUTY, 0);     break;  /* 左轮正转 */
            case 2:  motor_set(0, TEST_DUTY);     break;  /* 右轮正转 */
            case 3:  motor_set(TEST_DUTY, TEST_DUTY);   break;  /* 双正=前进 */
            case 4:  motor_set(-TEST_DUTY, -TEST_DUTY); break;  /* 双反=后退 */
            case 5:  motor_brake();               break;  /* 抱死 */
            default: motor_coast();               break;  /* 6、7 滑行 */
            }
        }

        /* ---- LED：250ms 翻转一次，说明程序活着（≈1Hz 闪） ---- */
        led_set((int)((now / PRINT_MS) & 1u));

        /* ---- 串口：每 250ms 一行 ---- */
        if ((int32_t)(now - next) >= 0) {
            int     raw_l = bsp_ir_read(0);   /* 原始电平 0/1 */
            int     raw_c = bsp_ir_read(1);
            int     raw_r = bsp_ir_read(2);
            uint8_t mask  = ir_mask();        /* 已按 IR_ACTIVE_LOW 归一化 */
            uint32_t sec  = t / 1000u;
            uint32_t ms   = t % 1000u;

            /*
             * 输出示例：
             *   T=3.250s ph=B-FWD ir=110(raw 110) mask=6 bat=1240 v
             * 判读：
             *   - 把探头放到黑线上，raw 应变化；若“压黑线 raw=1”，把 config.h
             *     的 IR_ACTIVE_LOW 改成 0 再测（当前按“压黑线=0”处理）；
             *   - 三路都朝下、都压黑时 mask 应为 7；全白 mask=0；
             *   - 若 raw 恒定不变：查模块 VCC/GND（3.3V）、DO 是否接到 PA1/PA2/PA3。
             */
            dbg_printf("T=%u.%us ph=%s ir=%d%d%d(raw %d%d%d) mask=%u bat=%u v\n",
                       (unsigned)sec, (unsigned)ms,
                       phase_name(ph),
                       raw_l, raw_c, raw_r,
                       (raw_l ^ (int)IR_ACTIVE_LOW),
                       (raw_c ^ (int)IR_ACTIVE_LOW),
                       (raw_r ^ (int)IR_ACTIVE_LOW),
                       (unsigned)mask,
                       (unsigned)(s_motor_phase ? battery_mv() : 0u)); /* 只在电机不出力的相位采电池，避免电机压降把读数拉低 */

            next += PRINT_MS;
            if ((int32_t)(now - next) > 50) {   /* 被打断过就重新对齐 */
                next = now + PRINT_MS;
            }
        }
    }
}
