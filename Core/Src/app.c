/**
 * @file    app.c
 * @brief   初级地图（OLED 分支）状态机：K1 起表、下坡、循迹、十字计数与显示。
 *
 * 流程：
 *   1. ST_INIT：上电自检 INIT_MS，电池电压过低报故障 1；
 *   2. ST_ARM：闪 LED 等待启动键 K1（PA0），消抖后同拍起步并开始计时；
 *   3. ST_DOWNHILL：两轮 DESCENT_PWM 低速下坡；离开起点 T 标并连续非全黑
 *      CROSS_REARM_MS 后进入 ST_TRACK 并武装十字检测（起点不计入 p）；
 *   4. ST_TRACK：三路红外差速循迹；三路全黑连续 CROSS_DEBOUNCE_MS 确认十字：
 *        p++ -> 查 route_cmd(p) -> 刷新 OLED 进度行 "P=xx CMD"
 *        -> ST_GO_STRAIGHT 直行通过 STRAIGHT_HOLD_MS -> 回 ST_TRACK 重新武装。
 *      本分支只实现显示与计数：LEFT / RIGHT / CLIMB 也先按直行通过占位，
 *      分别由 feat/b2-basic-turn、feat/b2-basic-climb 替换；
 *   5. 底部状态条：READY / DOWNHILL / TRACK / GO；顶部时间每 100ms 刷新。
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
static int16_t     s_pwm_l;          /* 最近一次左轮 PWM（遥测用） */
static int16_t     s_pwm_r;          /* 最近一次右轮 PWM（遥测用） */

static uint8_t     s_fault;          /* 故障码，0 正常 */
static uint32_t    s_disp_next;      /* 下一次刷新 OLED 时间的时刻（ms） */
static uint16_t    s_key_hold;       /* K1 连续按下的控制拍数（软件消抖） */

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

/** 进入故障状态：立即断输出（电机滑行），停表并显示 FAULT。 */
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

/** 十字确认后的统一处理：p 已自增，更新 OLED 进度并直行通过路口。 */
static void confirm_cross(uint32_t now)
{
    route_cmd_t cmd = route_cmd(s_cross_no);

    /* 本分支所有指令都先直行通过；LEFT/RIGHT/CLIMB 的显示仍按路线表原样给出。 */
    dbg_printf("cross p=%u cmd=%u t=%u\n", (unsigned)s_cross_no, (unsigned)cmd,
               (unsigned)run_timer_elapsed_ms(now));
    display_show_progress(s_cross_no, cmd);
    display_show_status("GO");
    go(ST_GO_STRAIGHT, now);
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
                s_key_hold = 0;
                go(ST_ARM, now);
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

    case ST_GO_STRAIGHT:
        led_set(1);
        straight_step(now, mask);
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
    s_key_hold      = 0;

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
