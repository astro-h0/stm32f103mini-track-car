/**
 * @file    app.c
 * @brief   初级地图（转弯分支）状态机：K1 起表、下坡、循迹、十字计数、
 *          按路线表直行通过 / 90° 左右转弯，OLED 显示时间/状态/进度。
 *
 * 流程：
 *   1. ST_INIT：上电自检 INIT_MS，电池电压过低报故障 1；
 *   2. ST_ARM：闪 LED 等待启动键 K1（PA0），消抖后同拍起步并开始计时；
 *   3. ST_DOWNHILL：两轮 DESCENT_PWM 低速下坡；离开起点 T 标并连续非全黑
 *      CROSS_REARM_MS 后进入 ST_TRACK 并武装十字检测（起点不计入 p）；
 *   4. ST_TRACK：三路红外差速循迹；三路全黑连续 CROSS_DEBOUNCE_MS 确认十字：
 *        p++ -> 查 route_cmd(p) -> 刷新 OLED 进度行 "P=xx CMD"，按指令分派：
 *          ROUTE_STRAIGHT -> ST_GO_STRAIGHT：两轮同速直行 STRAIGHT_HOLD_MS；
 *          ROUTE_LEFT/RIGHT -> ST_TURN_LEFT/RIGHT：原地差速转 TURN90_MS 后
 *              慢速找线（中线压黑即回循迹，线偏到对侧则反向回正，超时报故障 2）；
 *          ROUTE_CLIMB -> ST_CLIMB：不再使用循迹探头，两轮同速 CLIMB_PWM 直线冲坡，
 *              从确认 p11 起满 CLIMB_RUN_MS 后当拍停表、抱闸并进入 ST_STOP；
 *          ROUTE_STOP/default -> 安全停车；
 *      每次路口处理完都重新武装，避免同一个十字重复计数；
 *   5. ST_STOP：当拍抱闸并停表，保持 BRAKE_HOLD_MS 后进入 ST_DONE；
 *   6. ST_DONE：持续制动，OLED 显示冻结时间与 STOP。
 */
#include "app.h"
#include "config.h"
#include "board.h"
#include "motor.h"
#include "ir_sensor.h"
#include "telemetry.h"
#include "display.h"
#include "run_timer.h"
#include "route.h"

/* ---------------------------------------------------------------------------
 * PC 测试兜底（仅 GCC 主机构建）：测试可链接精简桩；Keil 下这段不编译，
 * 真实模块由工程源文件提供。
 * ------------------------------------------------------------------------- */
#if defined(__GNUC__) && !defined(__ARMCC_VERSION) && !defined(__CC_ARM)
__attribute__((weak)) void display_init(void) {}
__attribute__((weak)) void display_show_time(uint32_t elapsed_ms) { (void)elapsed_ms; }
__attribute__((weak)) void display_show_readings(uint32_t elapsed_ms, const telemetry_frame_t *frame)
{
    (void)elapsed_ms;
    (void)frame;
}
__attribute__((weak)) void display_show_status(const char *str) { (void)str; }
__attribute__((weak)) void display_show_progress(uint8_t cross_no, route_cmd_t cmd)
{
    (void)cross_no;
    (void)cmd;
}
__attribute__((weak)) void run_timer_reset(void) {}
__attribute__((weak)) void run_timer_start(uint32_t now_ms) { (void)now_ms; }
__attribute__((weak)) void run_timer_stop(uint32_t now_ms) { (void)now_ms; }
__attribute__((weak)) uint32_t run_timer_elapsed_ms(uint32_t now_ms) { (void)now_ms; return 0u; }
__attribute__((weak)) int key_start_pressed(void) { return 0; }
#endif

/* ---------------- 运行期状态 ---------------- */
static app_state_t s_state;          /* 当前状态 */
static uint32_t    s_enter;          /* 进入当前状态的时刻（ms） */
static uint32_t    s_next;           /* 下一次控制调度时刻（ms） */

static uint8_t     s_fwd_cnt;        /* 已完成圈数（OLED 分支尚无终点，保持 0） */
static uint8_t     s_finish_armed;   /* 已连续离开全黑 CROSS_REARM_MS，可计下一个十字 */
static uint8_t     s_clear_started;  /* 正在统计连续非全黑时长 */
static uint32_t    s_clear_t0;       /* 连续非全黑起始时刻（ms） */
static uint8_t     s_cross_no;       /* 已确认的十字序号 p（0 = 尚未经过十字） */
static uint8_t     s_cross_started;  /* 正在统计连续全黑时长（十字去抖） */
static uint32_t    s_cross_t0;       /* 连续全黑起始时刻（ms） */
static uint32_t    s_stop_t0;        /* 到达终点/坡道前停车时刻（ms） */
static int16_t     s_pwm_l;          /* 最近一次左轮 PWM（遥测用） */
static int16_t     s_pwm_r;          /* 最近一次右轮 PWM（遥测用） */

static uint8_t     s_fault;          /* 故障码，0 正常 */
static uint32_t    s_disp_next;      /* 下一次刷新 OLED 时间的时刻（ms） */
static uint16_t    s_key_hold;       /* K1 连续按下的控制拍数（软件消抖） */
static uint8_t     s_turn_to_slow;   /* 本次左转找线结束后是否进入慢速闭环循迹段 */
#if B2_DEBUG_STOP_ON_BLACK
static uint8_t     s_allblack_hold;  /* 复杂段三路全黑调试：已抱闸锁存停住 */
#endif
#if B2_IGNORE_FIRST_ALLBLACK
static uint8_t     s_black_ignore_used;   /* 第一次三路全黑是否已触发屏蔽 */
static uint8_t     s_black_event_active;  /* 第一次全黑的 2s 屏蔽窗口是否进行中 */
static uint32_t    s_black_t0;            /* 第一次全黑屏蔽窗口起始时刻（ms） */
static uint8_t     s_black_straight_active; /* 强制直行窗口是否进行中 */
static uint32_t    s_black_straight_t0;   /* 强制直行起始时刻（ms） */
static uint32_t    s_black_straight_ms;   /* 本次强制直行时长（500ms 或 1000ms） */
static uint8_t     s_black_second_used;   /* 第二次三路全黑是否已触发 */
static uint8_t     s_black_clear_seen;    /* 第一次全黑处理后是否已见过非全黑（用于区分第二次事件） */
static uint8_t     s_last_good_mask;      /* 上一次非全黑时的探头掩码，用于沿用转向 */
#endif

/* K1 消抖：把 KEY_DEBOUNCE_MS 换成控制拍数（向上取整，最小 1 拍）。 */
#define ARM_KEY_TICKS \
    ((uint16_t)((KEY_DEBOUNCE_MS + CONTROL_PERIOD_MS - 1u) / CONTROL_PERIOD_MS))

/* ---------------- 内部函数 ---------------- */

/** 切状态：统一记录进入时刻。 */
static void go(app_state_t s, uint32_t now)
{
    s_state = s;
    s_enter = now;
}

/** 进入故障状态：立即断输出（电机滑行），停表并显示 FAULT（1=低压，2=转弯找线超时）。 */
static void fault(uint8_t code, uint32_t now)
{
    motor_coast();
    s_pwm_l = 0;
    s_pwm_r = 0;
    beep_set(0);
    run_timer_stop(now);
    display_show_status("FAULT");
    s_fault = code;
    go(ST_FAULT, now);
}

/**
 * 电机统一出口：右轮补偿 + 限幅 [-1000,1000] + 写电机 + 更新遥测镜像。
 * 负值表示反转，用于急弯时内轮反打。
 */
static void out_pwm(int16_t l, int16_t r)
{
    r = (int16_t)(r + MOTOR_TRIM);

    if (l < -1000) { l = -1000; }
    if (l > 1000)  { l = 1000; }
    if (r < -1000) { r = -1000; }
    if (r > 1000)  { r = 1000; }

    motor_set(l, r);
    s_pwm_l = l;
    s_pwm_r = r;
}

/**
 * 循迹转向：只看左右两个探头，哪侧压黑就往哪侧打舵。
 *
 *   左黑（0x01 / 0x03） -> 左转：左轮慢/反转，右轮快
 *   右黑（0x04 / 0x06） -> 右转：右轮慢/反转，左轮快
 *   其他（居中/全白/左右同时黑/十字） -> 两轮同速直行
 *
 * 两档转弯：
 *   两路压黑（0x03/0x06）：内轮 SPEED_DEBUG_SLOW 温和差速，防止直道摆头；
 *   只剩外侧一路（0x01/0x04）：内轮 SPEED_DEBUG_HARD_SLOW 反转反打急转。
 */
static void steer_debug(uint8_t mask, int16_t *pl, int16_t *pr)
{
    int16_t l = (int16_t)SPEED_DEBUG;
    int16_t r = (int16_t)SPEED_DEBUG;
    uint8_t blk_l = (uint8_t)(mask & (1u << IR_L));
    uint8_t blk_r = (uint8_t)(mask & (1u << IR_R));

    if (mask == (uint8_t)IR_CROSS_MASK) {
        /* 十字：保持直行 */
    } else if (blk_l && !blk_r) {
        if (mask & (1u << IR_C)) {
            l = (int16_t)SPEED_DEBUG_SLOW;
            r = (int16_t)SPEED_DEBUG_FAST;
        } else {
            l = (int16_t)SPEED_DEBUG_HARD_SLOW;
            r = (int16_t)SPEED_DEBUG_HARD_FAST;
        }
    } else if (blk_r && !blk_l) {
        if (mask & (1u << IR_C)) {
            l = (int16_t)SPEED_DEBUG_FAST;
            r = (int16_t)SPEED_DEBUG_SLOW;
        } else {
            l = (int16_t)SPEED_DEBUG_HARD_FAST;
            r = (int16_t)SPEED_DEBUG_HARD_SLOW;
        }
    } else {
        /* 其余全部直行 */
    }

    *pl = l;
    *pr = r;
}

/** 循迹一拍：全白按居中直行，其余按掩码差速。 */
static void run_simple(uint8_t mask)
{
    int16_t l;
    int16_t r;
    if (mask == 0u) {
        mask = (uint8_t)(1u << IR_C);
    }

    steer_debug(mask, &l, &r);
    out_pwm(l, r);
}

/**
 * 复杂曲线慢速闭环循迹转向：与 steer_debug 同一套三路红外闭环规则，
 * 只是整体速度更低、差速按 SPEED_COMPLEX_* 标定，适合中央连续弯曲线路。
 */
static void steer_complex(uint8_t mask, int16_t *pl, int16_t *pr)
{
    int16_t l = (int16_t)SPEED_COMPLEX;
    int16_t r = (int16_t)SPEED_COMPLEX;
    uint8_t blk_l = (uint8_t)(mask & (1u << IR_L));
    uint8_t blk_r = (uint8_t)(mask & (1u << IR_R));

    if (mask == (uint8_t)IR_CROSS_MASK) {
        /* 十字：保持直行 */
    } else if (blk_l && !blk_r) {
        if (mask & (1u << IR_C)) {
            /* 左中同时压黑：原地左转（两轮等幅反向，车体保持原地不前进）。 */
            l = (int16_t)SPEED_COMPLEX_PIVOT_IN;
            r = (int16_t)SPEED_COMPLEX_PIVOT_OUT;
        } else {
            l = (int16_t)SPEED_COMPLEX_HARD_SLOW;
            r = (int16_t)SPEED_COMPLEX_HARD_FAST;
        }
    } else if (blk_r && !blk_l) {
        if (mask & (1u << IR_C)) {
            /* 中右同时压黑：原地右转（两轮等幅反向，车体保持原地不前进）。 */
            l = (int16_t)SPEED_COMPLEX_PIVOT_OUT;
            r = (int16_t)SPEED_COMPLEX_PIVOT_IN;
        } else {
            l = (int16_t)SPEED_COMPLEX_HARD_FAST;
            r = (int16_t)SPEED_COMPLEX_HARD_SLOW;
        }
    } else {
        /* 其余全部直行 */
    }

    *pl = l;
    *pr = r;
}

/** 复杂曲线段循迹一拍：全白按居中直行，其余按掩码慢速差速。 */
static void run_slow(uint8_t mask)
{
    int16_t l;
    int16_t r;
    if (mask == 0u) {
        mask = (uint8_t)(1u << IR_C);
    }

    steer_complex(mask, &l, &r);
    out_pwm(l, r);
}

#if B2_DIRECT_START_SLOW
/** 直接进入复杂曲线慢速循迹（测试用）：跳过 K1、下坡与前面路口，视为已过 p4。 */
static void start_direct_slow(uint32_t now)
{
    beep_set(0);
    s_fwd_cnt       = 0;
    s_cross_no      = 4u;
    s_finish_armed  = 0u;
    s_clear_started = 0u;
    s_clear_t0      = now;
    s_cross_started = 0u;
    s_cross_t0      = now;
    s_turn_to_slow  = 0u;
#if B2_DEBUG_STOP_ON_BLACK
    s_allblack_hold = 0u;
#endif
#if B2_IGNORE_FIRST_ALLBLACK
    s_black_ignore_used  = 0u;
    s_black_event_active = 0u;
    s_black_t0           = 0u;
    s_black_straight_active = 0u;
    s_black_straight_t0  = 0u;
    s_black_straight_ms  = 0u;
    s_black_second_used  = 0u;
    s_black_clear_seen   = 0u;
    s_last_good_mask     = (uint8_t)(1u << IR_C);
#endif
    run_timer_start(now);
    display_show_progress(4u, ROUTE_LEFT_SLOW);
    display_show_status("SLOW");
    go(ST_TRACK_SLOW, now);
}
#endif

/** 启动起步：复位十字序号/计时/武装状态，同拍启动计时，进入低速下坡。 */
static void start_run(uint32_t now)
{
    beep_set(0);
    s_fwd_cnt       = 0;
    s_cross_no      = 0;
    s_finish_armed  = 0u;
    s_clear_started = 0u;
    s_clear_t0      = now;
    s_cross_started = 0u;
    s_cross_t0      = now;
    run_timer_start(now);
    display_show_progress(0u, ROUTE_STOP);   /* P=00 ---- */
    display_show_status("DOWNHILL");
    go(ST_DOWNHILL, now);
}

/** 检测到终点 T 标（或 ROUTE_STOP）：当拍抱闸并冻结计时。 */
static void start_stop(uint32_t now)
{
    s_stop_t0 = now;
    motor_brake();
    run_timer_stop(now);
    dbg_printf("run_stop p=%u ms=%u\n", (unsigned)s_cross_no,
               (unsigned)run_timer_elapsed_ms(now));
    display_show_time(run_timer_elapsed_ms(now));
    display_show_status("STOP");
    s_pwm_l = 0;
    s_pwm_r = 0;
    go(ST_STOP, now);
}

/** 停车保持 BRAKE_HOLD_MS 后进入 ST_DONE（保持制动、冻结时间）。 */
static void stop_step(uint32_t now)
{
    if ((uint32_t)(now - s_stop_t0) < BRAKE_HOLD_MS) {
        motor_brake();
    } else {
        s_pwm_l = 0;
        s_pwm_r = 0;
        led_set(1);
        beep_set(1);
        go(ST_DONE, now);
    }
}

/**
 * 原地差速转：left 的含义是“车体物理方向左转”，left=0 为物理右转。
 * outer 为外轮（正数 = 前进）；inner 为内轮带符号指令（负值 = 反转，直接来自 config.h）。
 * 本车循迹链路左右整体镜像（见 config.h TURN_MIRROR）：物理左转要发逻辑右转指令。
 */
static void pivot(uint8_t left, int16_t outer, int16_t inner)
{
#if TURN_MIRROR
    left = left ? 0u : 1u;
#endif
    if (left) {
        out_pwm(inner, outer);
    } else {
        out_pwm(outer, inner);
    }
}

/** 十字确认后的分派：p 已自增，查表决定直行 / 90° 转弯 / 上坡。 */
static void confirm_cross(uint32_t now)
{
    route_cmd_t cmd = route_cmd(s_cross_no);

    dbg_printf("cross p=%u cmd=%u t=%u\n", (unsigned)s_cross_no, (unsigned)cmd,
               (unsigned)run_timer_elapsed_ms(now));
    display_show_progress(s_cross_no, cmd);

    s_turn_to_slow = (cmd == ROUTE_LEFT_SLOW) ? 1u : 0u;

    /* p5 特例：先慢速直行 P5_PRE_LEFT_MS 让车身对正路口，再左转 90°；
     * p3/p4 仍然立即左转，不受影响。 */
    if (cmd == ROUTE_LEFT && s_cross_no == 5u) {
        display_show_status("GO");
        go(ST_PRE_LEFT, now);
        return;
    }

    switch (cmd) {
    case ROUTE_LEFT:
    case ROUTE_LEFT_SLOW:
        display_show_status("LEFT");
        go(ST_TURN_LEFT, now);
        break;
    case ROUTE_RIGHT:
        display_show_status("RIGHT");
        go(ST_TURN_RIGHT, now);
        break;
    case ROUTE_STRAIGHT:
        display_show_status("GO");
        go(ST_GO_STRAIGHT, now);
        break;
    case ROUTE_CLIMB:
        display_show_status("CLIMB");
        s_finish_armed  = 0u;
        s_clear_started = 0u;
        s_cross_started = 0u;
        go(ST_CLIMB, now);
        break;
    case ROUTE_STOP:
    default:
        s_fwd_cnt++;
        start_stop(now);
        break;
    }
}

/**
 * 90° 转弯一拍（left=1 左转 / left=0 右转）：
 *   阶段 A（TURN90_MS 内）：原地差速旋转；
 *   阶段 B（之后）：慢速找线——中间探头压黑即找到新方向中线，回普通循迹；
 *                   左转时线偏到右探头说明转过头，改慢速右转回正（右转对称）；
 *                   阶段 B 超过 TURN_FIND_TIMEOUT_MS 仍未找到 -> 故障 2。
 */
static void turn_step(uint32_t now, uint8_t mask, uint8_t left)
{
    uint32_t elapsed = (uint32_t)(now - s_enter);
    uint8_t  blk_l = (uint8_t)(mask & (1u << IR_L));
    uint8_t  blk_c = (uint8_t)(mask & (1u << IR_C));
    uint8_t  blk_r = (uint8_t)(mask & (1u << IR_R));
    uint8_t  see_l = blk_l;      /* 车体物理左侧探头压黑 */
    uint8_t  see_r = blk_r;      /* 车体物理右侧探头压黑 */

#if TURN_MIRROR
    /* 本车传感器左右整体镜像：IR_L 实际装在车体右侧（见 config.h TURN_MIRROR）。 */
    see_l = blk_r;
    see_r = blk_l;
#endif

    if (elapsed < TURN90_MS) {
        pivot(left, (int16_t)TURN90_OUTER_PWM, (int16_t)TURN90_INNER_PWM);
        return;
    }

    if (blk_c) {
        /* 中线已找回：普通左转回 ST_TRACK；ROUTE_LEFT_SLOW 则进入
         * ST_TRACK_SLOW 低速闭环循迹复杂曲线段，并重新武装十字检测。 */
        s_finish_armed  = 0u;
        s_clear_started = 0u;
        s_cross_started = 0u;
        if (s_turn_to_slow) {
            s_turn_to_slow = 0u;
            display_show_status("SLOW");
            go(ST_TRACK_SLOW, now);
            run_slow(mask);
        } else {
            display_show_status("TRACK");
            go(ST_TRACK, now);
            run_simple(mask);
        }
        return;
    }

    if (elapsed >= TURN90_MS + TURN_FIND_TIMEOUT_MS) {
        fault(2, now);
        return;
    }

    if (left) {
        pivot(see_r ? 0u : 1u, (int16_t)TURN_FIND_PWM, (int16_t)TURN_FIND_INNER_PWM);
    } else {
        pivot(see_l ? 1u : 0u, (int16_t)TURN_FIND_PWM, (int16_t)TURN_FIND_INNER_PWM);
    }
}

/**
 * 上坡一拍（ST_CLIMB）：完全忽略循迹探头，两轮同速 CLIMB_PWM 直行；
 * 从确认 p11 进入本状态起满 CLIMB_RUN_MS，当拍停表、短路抱闸并进入 ST_STOP
 * （随后 ST_DONE 保持制动/坡道驻车、冻结时间）。
 */
static void climb_step(uint32_t now)
{
    if ((uint32_t)(now - s_enter) >= CLIMB_RUN_MS) {
        s_fwd_cnt++;
        start_stop(now);
        return;
    }
    out_pwm((int16_t)CLIMB_PWM, (int16_t)CLIMB_PWM);
}

/** 十字处直行通过一拍：同速直行直到 STRAIGHT_HOLD_MS 后回到普通循迹。 */
static void straight_step(uint32_t now, uint8_t mask)
{
    if ((uint32_t)(now - s_enter) >= STRAIGHT_HOLD_MS) {
        s_finish_armed  = 0u;
        s_clear_started = 0u;
        s_cross_started = 0u;
        display_show_status("TRACK");
        go(ST_TRACK, now);
        run_simple(mask);           /* 同拍恢复普通循迹 */
        return;
    }
    out_pwm((int16_t)SPEED_DEBUG, (int16_t)SPEED_DEBUG);
}

/** 故障指示：LED 按 250ms 节拍闪烁，每个周期亮 s_fault 次。 */
static void fault_led(uint32_t now)
{
    uint32_t period = (uint32_t)s_fault + 2u;
    uint32_t p      = (now / 250u) % period;
    led_set(p < s_fault);
}

/** 同一帧数据供串口遥测和 OLED 使用。 */
static void telemetry_report(uint32_t now, uint8_t mask, int8_t err)
{
    telemetry_frame_t f;

    f.state   = (uint32_t)s_state;
    f.mask    = (uint32_t)mask;
    f.err     = (int32_t)err;
    f.pwm_l   = (int32_t)s_pwm_l;
    f.pwm_r   = (int32_t)s_pwm_r;
    f.fwd_cnt = (uint32_t)s_fwd_cnt;
    f.rev_cnt = 0u;
    f.battery_mv = battery_mv();
    f.fault   = (uint32_t)app_fault_code();

    telemetry_task(now, &f);

    if ((int32_t)(now - s_disp_next) >= 0) {
        s_disp_next = now + TELEMETRY_PERIOD_MS;
        display_show_time(run_timer_elapsed_ms(now));
    }
    /* 运行中只刷顶部时间（脏列少、阻塞短）；中部进度行只在十字/状态变化时
     * 刷新，不周期刷遥测区，避免 I2C 阻塞打断高速循迹控制。 */
}

/** 一个控制周期的总调度。 */
static void step(uint32_t now)
{
    uint8_t mask = ir_mask();
    uint8_t raw  = (mask == (uint8_t)IR_CROSS_MASK) ? 1u : 0u;
    int8_t  err  = ir_error();

    switch (s_state) {
    case ST_INIT:
        /* 自检：等电池采样稳定，低于阈值报故障 1；
         * 电池分压没接/悬空时读数为 0 附近，不据此判低压。 */
        beep_set(1);
        if (now - s_enter >= INIT_MS) {
            uint16_t mv = battery_mv();
            if (mv >= 3000u && mv < BAT_LOW_MV) {
                fault(1, now);
            } else {
#if B2_DIRECT_START_SLOW
                start_direct_slow(now);
#else
                s_key_hold = 0;
                go(ST_ARM, now);
#endif
            }
        }
        break;

    case ST_ARM:
        /* 等待启动键 K1（PA0）稳定按下 KEY_DEBOUNCE_MS 即起步并同拍起表。 */
        beep_set(0);
        led_set((((now - s_enter) / 500u) & 1u) ? 1 : 0);
        if (key_start_pressed()) {
            if (s_key_hold < ARM_KEY_TICKS) {
                s_key_hold++;
            }
            if (s_key_hold >= ARM_KEY_TICKS) {
                start_run(now);
            }
        } else {
            s_key_hold = 0;
        }
        break;

    case ST_DOWNHILL:
        /* 低速两轮同速下坡；仍压着起点 T 标（全黑）时不计时武装。
         * 离开全黑并连续非全黑 CROSS_REARM_MS -> 已到坡下平路，转普通循迹。 */
        if (raw) {
            s_clear_started = 0u;
            s_cross_started = 0u;
        } else if (!s_clear_started) {
            s_clear_started = 1u;
            s_clear_t0 = now;
        } else if ((uint32_t)(now - s_clear_t0) >= CROSS_REARM_MS) {
            s_finish_armed  = 1u;   /* 已在坡下稳定看到线，直接武装十字检测 */
            s_clear_started = 0u;
            s_cross_started = 0u;
            display_show_status("TRACK");
            go(ST_TRACK, now);
        }
        led_set(1);
        out_pwm((int16_t)DESCENT_PWM, (int16_t)DESCENT_PWM);
        break;

    case ST_TRACK:
        if (!s_finish_armed) {
            /* 离开全黑后必须连续 CROSS_REARM_MS 非全黑才武装，
             * 避免起点 T 标/刚处理完的路口边缘抖动导致重复计数。 */
            if (raw) {
                s_clear_started = 0u;
                s_cross_started = 0u;
            } else if (!s_clear_started) {
                s_clear_started = 1u;
                s_clear_t0 = now;
            } else if ((uint32_t)(now - s_clear_t0) >= CROSS_REARM_MS) {
                s_finish_armed = 1u;
            }
        } else if (raw) {
            /* 已武装且三路全黑：连续满 CROSS_DEBOUNCE_MS 才确认一个十字。 */
            if (!s_cross_started) {
                s_cross_started = 1u;
                s_cross_t0 = now;
            } else if ((uint32_t)(now - s_cross_t0) >= CROSS_DEBOUNCE_MS) {
                s_cross_started = 0u;
                s_finish_armed  = 0u;
                s_clear_started = 0u;
                s_cross_no++;
                confirm_cross(now);
                break;
            }
        } else {
            s_cross_started = 0u;
        }
        led_set(1);
        run_simple(mask);
        break;

    case ST_TRACK_SLOW:
#if B2_IGNORE_FIRST_ALLBLACK
        /* 2s 屏蔽结束后先强制直行 0.5s，再恢复正常循迹。 */
        if (s_black_straight_active) {
            if ((uint32_t)(now - s_black_straight_t0) >= s_black_straight_ms) {
                s_black_straight_active = 0u;
                display_show_status("SLOW");
            } else {
                led_set(1);
                out_pwm((int16_t)SPEED_COMPLEX, (int16_t)SPEED_COMPLEX);
                break;
            }
        }
        /* 屏蔽第一次三路全黑 2s：从首次全黑开始计时，2s 内任意全黑都忽略，
         * 不刹车、不计十字，沿用上一次非全黑掩码继续转向；2s 后强制直行 0.5s。 */
        if (!s_black_ignore_used && raw) {
            s_black_ignore_used  = 1u;
            s_black_event_active = 1u;
            s_black_t0           = now;
            display_show_status("MASK");
        }
        if (s_black_event_active) {
            if ((uint32_t)(now - s_black_t0) >= B2_ALLBLACK_IGNORE_MS) {
                s_black_event_active    = 0u;
                s_black_straight_active = 1u;
                s_black_straight_t0     = now;
                s_black_straight_ms     = B2_ALLBLACK_STRAIGHT_MS;
                display_show_status("GO");
                led_set(1);
                out_pwm((int16_t)SPEED_COMPLEX, (int16_t)SPEED_COMPLEX);
                break;
            } else {
                /* 整个 2s 窗口内探头状态冻结为首次全黑前的那一帧，
                 * 不采信期间任何新读数，始终按该状态继续转向。 */
                led_set(1);
                run_slow(s_last_good_mask);
                break;
            }
        }
        if (!raw) {
            s_last_good_mask = mask;
            if (s_black_ignore_used) {
                s_black_clear_seen = 1u;
            }
        }
        /* 第二次识别到三路全黑：不看探头强制直行 1s，之后恢复正常慢速循迹。 */
        if (s_black_ignore_used && s_black_clear_seen &&
            !s_black_second_used && raw) {
            s_black_second_used     = 1u;
            s_black_straight_active = 1u;
            s_black_straight_t0     = now;
            s_black_straight_ms     = B2_SECOND_ALLBLACK_STRAIGHT_MS;
            display_show_status("GO");
            led_set(1);
            out_pwm((int16_t)SPEED_COMPLEX, (int16_t)SPEED_COMPLEX);
            break;
        }
#endif
#if B2_DEBUG_STOP_ON_BLACK
        /* 调试观察：复杂段遇到三路全黑持续 CROSS_DEBOUNCE_MS -> 抱闸停住并锁存，
         * OLED 状态显示 ALLBLK，不再当成 p5 触发 90° 转弯。 */
        if (s_allblack_hold) {
            led_set(1);
            s_pwm_l = 0;
            s_pwm_r = 0;
            motor_brake();
            break;
        }
        if (raw) {
            if (!s_cross_started) {
                s_cross_started = 1u;
                s_cross_t0 = now;
            } else if ((uint32_t)(now - s_cross_t0) >= CROSS_DEBOUNCE_MS) {
                s_cross_started = 0u;
                s_allblack_hold  = 1u;
                display_show_status("ALLBLK");
                s_pwm_l = 0;
                s_pwm_r = 0;
                motor_brake();
                break;
            }
            led_set(1);
            run_slow(mask);
            break;
        }
        s_cross_started = 0u;
        led_set(1);
        run_slow(mask);
#else
        /* 复杂曲线低速闭环循迹：十字识别/重新武装逻辑与 ST_TRACK 完全一致，
         * 只是每拍用 run_slow 按复杂段参数差速。 */
        if (!s_finish_armed) {
            if (raw) {
                s_clear_started = 0u;
                s_cross_started = 0u;
            } else if (!s_clear_started) {
                s_clear_started = 1u;
                s_clear_t0 = now;
            } else if ((uint32_t)(now - s_clear_t0) >= CROSS_REARM_MS) {
                s_finish_armed = 1u;
            }
        } else if (raw) {
            if (!s_cross_started) {
                s_cross_started = 1u;
                s_cross_t0 = now;
            } else if ((uint32_t)(now - s_cross_t0) >= CROSS_DEBOUNCE_MS) {
                s_cross_started = 0u;
                s_finish_armed  = 0u;
                s_clear_started = 0u;
                s_cross_no++;
                confirm_cross(now);
                break;
            }
        } else {
            s_cross_started = 0u;
        }
        led_set(1);
        run_slow(mask);
#endif
        break;

    case ST_GO_STRAIGHT:
        led_set(1);
        straight_step(now, mask);
        break;

    case ST_PRE_LEFT:
        /* p5 黑十字确认后：先按当前慢速直行 P5_PRE_LEFT_MS，再进入左转 90°。 */
        led_set(1);
        if ((uint32_t)(now - s_enter) >= P5_PRE_LEFT_MS) {
            display_show_status("LEFT");
            go(ST_TURN_LEFT, now);
            turn_step(now, mask, 1u);
            break;
        }
        out_pwm((int16_t)SPEED_COMPLEX, (int16_t)SPEED_COMPLEX);
        break;

    case ST_TURN_LEFT:
        led_set(1);
        turn_step(now, mask, 1u);
        break;

    case ST_TURN_RIGHT:
        led_set(1);
        turn_step(now, mask, 0u);
        break;

    case ST_CLIMB:
        led_set(1);
        climb_step(now);
        break;

    case ST_STOP:
        stop_step(now);
        break;

    case ST_DONE:
        /* 保持制动（或坡道驻车小 PWM 向上顶），OLED 时间/状态冻结；
         * 蜂鸣器响 BEEP_DONE_MS 后静音 */
        led_set(1);
        beep_set((now - s_enter) < BEEP_DONE_MS ? 1 : 0);
#if CLIMB_HOLD_PWM > 0
        out_pwm((int16_t)CLIMB_HOLD_PWM, (int16_t)CLIMB_HOLD_PWM);
#else
        motor_brake();
#endif
        break;

    case ST_FAULT:
        fault_led(now);
        break;

    default:
        break;
    }

    telemetry_report(now, mask, err);
}

/* ---------------- 对外接口 ---------------- */

void app_init(void)
{
    motor_coast();
    beep_set(0);

    s_fault         = 0;
    s_pwm_l         = 0;
    s_pwm_r         = 0;
    s_fwd_cnt       = 0;
    s_cross_no      = 0;
    s_finish_armed  = 0u;
    s_clear_started = 0u;
    s_clear_t0      = 0u;
    s_cross_started = 0u;
    s_cross_t0      = 0u;
    s_stop_t0       = 0u;
    s_key_hold      = 0;
    s_turn_to_slow  = 0u;
#if B2_DEBUG_STOP_ON_BLACK
    s_allblack_hold = 0u;
#endif
#if B2_IGNORE_FIRST_ALLBLACK
    s_black_ignore_used  = 0u;
    s_black_event_active = 0u;
    s_black_t0           = 0u;
    s_black_straight_active = 0u;
    s_black_straight_t0  = 0u;
    s_black_straight_ms  = 0u;
    s_black_second_used  = 0u;
    s_black_clear_seen   = 0u;
    s_last_good_mask     = (uint8_t)(1u << IR_C);
#endif

    {
        uint32_t now = millis();
        s_next       = now;
        s_disp_next  = now;
        telemetry_init(now);
        display_init();
        run_timer_reset();
        display_show_time(0u);
        display_show_progress(0u, ROUTE_STOP);
        display_show_status("READY");
        go(ST_INIT, now);
    }

    led_set(0);
}

void app_tick(void)
{
    uint32_t now = millis();

    if ((int32_t)(now - s_next) < 0) {
        return;
    }

    s_next += CONTROL_PERIOD_MS;
    if ((int32_t)(now - s_next) > 50) {
        s_next = now + CONTROL_PERIOD_MS;
    }

    step(now);
}

app_state_t app_state(void)
{
    return s_state;
}

uint8_t app_fault_code(void)
{
    return s_fault;
}

uint8_t app_fwd_laps(void)
{
    return s_fwd_cnt;
}

uint8_t app_cross_count(void)
{
    return s_cross_no;
}
