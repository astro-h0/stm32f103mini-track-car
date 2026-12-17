/**
 * @file    lap_counter.c
 * @brief   十字事件检测：全黑持续 CROSS_BLACK_MS 报一次；离开“全黑”持续
 *          CROSS_REARM_MS 才重新武装。把 CROSS_REARM_MS 设为 0 时，首个非全黑
 *          采样立即重新武装。上电时车压在十字上，因此初始不武装。
 *
 * 关键：复位判据是 **“不再是三路全黑”**，不是“三路全白”。
 * 车道线本身就是黑的，车压过胶带后会立刻回到 m=2（中线压线），
 * 这一刻就算离开十字，150ms 后自动复位，下一圈照样能计。
 * 若写成“必须全白”，黑线赛道上永远复位不了，只能计到 1 圈。
 *
 *
 * 为什么需要这套状态机：
 *   1) 车体长度 > 十字宽度，或车在十字上抖动时，三路会反复全黑/全白，
 *      只靠“进入全黑”计数会把一圈数成好几圈；
 *   2) 车速不同，压在十字上的时间也不同（几十 ms），必须用时间窗而不是沿触发；
 *   3) 报事件后立即失能，必须“真的离开十字且稳定”才能再计，避免重复。
 */
#include "lap_counter.h"
#include "config.h"

void cross_init(cross_t *c)
{
    c->armed         = 0;     /* 上电默认不武装：车就停在起点十字上 */
    c->in_cross      = 0;
    c->fired         = 0;
    c->cross_ms      = 0;
    c->clear_started = 0;
    c->clear_ms      = 0;
}

void cross_disarm(cross_t *c)
{
    c->armed         = 0;
    c->fired         = 0;
    c->in_cross      = 0;
    c->clear_started = 0;
}

/**
 * 每个 5ms 控制周期调用一次。
 * @return 1 = 本次调用产生一个十字事件（计一圈），其余 0。
 */
uint8_t cross_update(cross_t *c, uint8_t raw, uint32_t now)
{
    uint8_t event = 0;

    if (raw) {
        /* ---- 当前处于全黑 ---- */
        c->clear_started = 0;         /* 又压到全黑，离开计时取消 */

        if (!c->in_cross) {
            c->in_cross = 1;          /* 刚进入全黑：记录起始时刻 */
            c->cross_ms = now;
            c->fired    = 0;
        }

        /* 已武装且本次全黑没报过 -> 报一次，随后失能等离开。
         * CROSS_BLACK_MS = 0 时这里恒定成立：**读到全黑的那一拍就计一圈**。
         * 用 int32_t 比较，避免 “unsigned >= 0 恒真” 这类编译告警。 */
        {
            int32_t held = (int32_t)(now - c->cross_ms);
            if (c->armed && !c->fired && held >= (int32_t)CROSS_BLACK_MS) {
                event    = 1;
                c->fired = 1;
                c->armed = 0;         /* 等离开十字后重新武装 */
            }
        }
    } else {
        /* ---- 当前不在全黑 ---- */
        c->in_cross = 0;

        if (!c->armed) {
            /* 刚离开十字（不再是三路全黑，压回车道线也算）：开始计时，够长才重新武装 */
            if (!c->clear_started) {
                c->clear_started = 1;
                c->clear_ms      = now;
            }
            if ((int32_t)(now - c->clear_ms) >= (int32_t)CROSS_REARM_MS) {
                c->armed         = 1;
                c->clear_started = 0;
            }
        } else {
            /* 已武装且不在十字上，保持即可 */
            c->clear_started = 0;
        }
    }

    return event;
}
