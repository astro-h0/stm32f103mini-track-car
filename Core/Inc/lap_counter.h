/**
 * @file    lap_counter.h
 * @brief   十字/计圈检测（纯逻辑，基于“三路全黑”的时间状态机）。
 *
 * 关键点：一个十字只能报一次事件。
 *   - 全黑持续 CROSS_BLACK_MS 才报事件（去抖）；
 *   - 报完立即解除武装。复位判据是 **“不再是三路全黑”持续 CROSS_REARM_MS**，
 *     不是“三路全白”：压过胶带后车立刻回到 m=2（压着车道线），
 *     那就算离开，黑线赛道上也能一圈圈正常计；
 *   - 起步时车就压在十字上，所以上电默认不武装，由 app 起步时显式 disarm。
 */
#ifndef LAP_COUNTER_H
#define LAP_COUNTER_H

#include <stdint.h>

/** 十字检测状态（由调用方分配，lap_counter 内部只读改写字段）。 */
typedef struct {
    uint8_t  armed;        /* 已武装：下一次全黑算一次事件 */
    uint8_t  in_cross;     /* 当前处于全黑 */
    uint8_t  fired;        /* 本次全黑已经报过事件（同一次不重复报） */
    uint32_t cross_ms;     /* 本次全黑开始时刻（ms） */
    uint8_t  clear_started;/* 已进入“离开十字”计时（不再是全黑） */
    uint32_t clear_ms;     /* 本次离开十字的开始时刻（ms） */
} cross_t;

/** 初始化：全部清零且不武装（上电车在十字上时不误计数）。 */
void    cross_init(cross_t *c);

/** 强制解除武装：掉头/复位后调用，直到再次“离开全黑”持续 150ms 才恢复。 */
void    cross_disarm(cross_t *c);

/**
 * 每个控制周期调用一次。
 * @param c   状态
 * @param raw 当前是否“三路全黑”（0/1，一般传 ir_cross()）
 * @param now 当前毫秒数
 * @return    1 = 刚刚完成一次十字事件（可用于计圈），0 = 无事件
 */
uint8_t cross_update(cross_t *c, uint8_t raw, uint32_t now);

#endif /* LAP_COUNTER_H */
