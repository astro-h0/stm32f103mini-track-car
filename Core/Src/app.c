/**
 * @file    app.c
 * @brief   业务状态机：循迹、圈数检测、电机制动和 OLED 计时。
 *
 * 默认 ONE_LAP_STOP_ENABLE=1：上电自检后在 ST_ARM 等启动键（PA0）按下，
 * 按下后同拍起步并启动计时；离开起点十字并连续非全黑 CROSS_REARM_MS 才允许
 * 完成，且起步后 ONE_LAP_MIN_MS 内忽略全黑，避免起点胶带边缘误触发。
 * 再次三路全黑的当拍短路制动并停表，BRAKE_HOLD_MS 后提示完成，持续抱闸。
 * ONE_LAP_STOP_ENABLE=0 时保留原有调试/正反向多圈流程。
 * 5cm 停车精度需要在实车上结合速度、传感器位置和地面摩擦标定。
 *
 * 状态切换全部通过 go()，进状态时记录 s_enter（用于超时/动画）；出错走 fault()。
 * 时间基准：board_tick_1ms() 每 1ms 加一；本文件按 5ms（CONTROL_PERIOD_MS）调度一次。
 */
#include "app.h"
#include "config.h"
#include "board.h"
#include "motor.h"
#include "ir_sensor.h"
#include "line_follow.h"
#include "lap_counter.h"
#include "selftest.h"
#include "telemetry.h"
#include "display.h"
#include "run_timer.h"

/* ---------------------------------------------------------------------------
 * PC 测试兜底（仅 GCC 主机构建）：app.c 现在要调 OLED/计时器，但 tests 的
 * 链接清单里没有 display.c/run_timer.c，stub_board.c 也没有 key_start_pressed。
 * 这里给弱符号，只为让既有 PC 测试继续链接；强定义（真实模块/板级实现）
 * 一律覆盖它。Keil（__CC_ARM / __ARMCC_VERSION）下这段整体不编译——所以
 * 固件工程若忘了把 display.c、run_timer.c 加进 uvprojx，会直接链接报错，
 * 而不是“静默黑屏”。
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
__attribute__((weak)) void run_timer_reset(void) {}
__attribute__((weak)) void run_timer_start(uint32_t now_ms) { (void)now_ms; }
__attribute__((weak)) void run_timer_stop(uint32_t now_ms) { (void)now_ms; }
__attribute__((weak)) uint32_t run_timer_elapsed_ms(uint32_t now_ms) { (void)now_ms; return 0u; }
__attribute__((weak)) int key_start_pressed(void) { return 0; }
#endif

/* ---------------- 运行期状态 ---------------- */
static app_state_t s_state;       /* 当前状态 */
static uint32_t    s_enter;       /* 进入当前状态的时刻（ms） */
static uint32_t    s_next;        /* 下一次控制调度时刻（ms） */

static uint32_t    s_lap_t0;      /* 本圈起点时刻（过十字瞬间） */
static uint32_t    s_lap_ref;     /* 最近一整圈用时（ms），末圈降速据此推算 */
static uint8_t     s_fwd_cnt;     /* 正向已完成圈数 */
static uint8_t     s_rev_cnt;     /* 反向已完成圈数 */

static cross_t     s_cross;       /* 十字检测器（去抖 + 计时） */
static uint8_t     s_finish_armed; /* 单圈模式：已连续离开全黑 CROSS_REARM_MS */
static uint8_t     s_clear_started; /* 单圈模式：正在统计连续非全黑时长 */
static uint32_t    s_clear_t0;    /* 连续非全黑起始时刻（ms） */
static uint32_t    s_run_t0;      /* 单圈模式本次起步时刻（ms） */
static uint16_t    s_lost_ms;     /* 连续丢线时长（ms） */

static int16_t     s_base;        /* 基准速度（左右轮同值），经斜坡后写电机 */
static int16_t     s_pwm_l;       /* 最近一次左轮 PWM（遥测用） */
static int16_t     s_pwm_r;       /* 最近一次右轮 PWM（遥测用） */

static uint8_t     s_turn_phase;  /* 掉头阶段：0 先刹停，1 原地旋转 */
static uint32_t    s_turn_t0;     /* 旋转开始时刻 */

static uint32_t    s_stop_t0;     /* 停车斜坡起点时刻 */
static int16_t     s_stop_v;      /* 停车斜坡起始速度 */

static uint8_t     s_fault;       /* 故障码，0 正常；见 fault() 调用处 */

static uint32_t    s_disp_next;   /* 下一次刷新 OLED 时间的时刻（ms） */
static uint32_t    s_read_next;   /* 下一次刷新 OLED 遥测行的时刻（ms） */
static uint16_t    s_key_hold;    /* K1 连续按下的控制拍数（软件消抖） */

/* K1 消抖：把 KEY_DEBOUNCE_MS 换成控制拍数（向上取整，最小 1 拍）。 */
#define ARM_KEY_TICKS \
    ((uint16_t)((KEY_DEBOUNCE_MS + CONTROL_PERIOD_MS - 1u) / CONTROL_PERIOD_MS))

/* 调试模式开关的运行期副本：只为了让两条分支都参与编译（否则没走到的
 * 那段会被编译器判成“定义了没用”，Keil 报 #177-D、gcc -Werror 直接失败）。
 * 编译器看到常量会自己把死分支优化掉，不影响代码体积。 */
static const uint8_t s_debug_mode = (uint8_t)DEBUG_FULL_SPEED;

/* 调试模式是否自动掉头：0=只循迹（master 用），1=计满圈数掉头（turn-test 合并后用）。 */
static const uint8_t s_dbg_uturn = (uint8_t)DEBUG_UTURN_ENABLE;
static const uint8_t s_one_lap_stop = (uint8_t)ONE_LAP_STOP_ENABLE;

/* ---------------- 内部函数 ---------------- */

/** 切状态：统一记录进入时刻，供超时与指示动画使用。 */
static void go(app_state_t s, uint32_t now)
{
    s_state = s;
    s_enter = now;
}

/** 进入故障状态：立即断输出（电机滑行），记录故障码。 */
static void fault(uint8_t code, uint32_t now)
{
    motor_coast();
    s_pwm_l = 0;              /* 遥测镜像一起清零：否则故障后串口还印着 650，
                               * 看着像“还在输出”，实际电机早已断电 */
    s_pwm_r = 0;
    beep_set(0);
    run_timer_stop(now);          /* 故障即停表：显示冻结在出错时刻 */
    display_show_status("FAULT");
    s_fault = code;
    go(ST_FAULT, now);
}

/**
 * 电机统一出口：右轮补偿 + 限幅 + 写电机 + 更新遥测镜像。
 *
 * MOTOR_TRIM 用来吃掉“两轮同占空比、实际转速不同”的个体差异（电机本身、
 * 齿轮箱、轮胎直径、L298N 两路压降）。默认 0 表示不做补偿，
 * 车如果直行时往一边偏，按 config.h 的说明填正/负值。
 */
static void out_pwm_range(int16_t l, int16_t r, int16_t lo)
{
    r = (int16_t)(r + MOTOR_TRIM);

    if (l < lo)   { l = lo; }
    if (l > 1000) { l = 1000; }
    if (r < lo)   { r = lo; }
    if (r > 1000) { r = 1000; }

    motor_set(l, r);
    s_pwm_l = l;
    s_pwm_r = r;
}

static void out_pwm(int16_t l, int16_t r)
{
    out_pwm_range(l, r, 0);
}

/** 开始正向跑圈：重置传感器滤波、圈数、本圈计时与基准速度。 */
static void enter_run_fwd(uint32_t now)
{
    cross_disarm(&s_cross);       /* 起步时压在十字上，先解除武装 */
    lf_reset();
    beep_set(0);                  /* 起步：关掉倒计时提示音 */
    s_base   = 0;
    s_lost_ms = 0;
    s_fwd_cnt = 0;
    s_rev_cnt = 0;
    s_lap_t0  = now;
    s_lap_ref = LAP_GUESS_MS;     /* 还没跑过，先用猜测值 */
    go(ST_RUN_FWD, now);
}

/**
 * 起跑：启动计时、点亮状态条、进入正向循迹。
 *
 * 计时器是单次语义（run_timer_start 重复调用无副作用），所以 K1 与
 * START_DELAY_MS 兜底谁先到都可以安全调用。
 */
static void start_run(uint32_t now)
{
    s_run_t0        = now;
    s_finish_armed  = 0u;
    s_clear_started = 0u;
    s_clear_t0      = now;
    enter_run_fwd(now);
    run_timer_start(now);
    display_show_status("RUN");
}
 
/**
 * 计算当前目标基准速度。
 * @param now 当前 ms
 * @param fwd 1=正向段，0=反向段
 * @return 巡航速度 SPEED_CRUISE，或末圈进入降速窗口后的 SPEED_APPROACH
 *
 * 降速判据：当前是最后一段的最后 1 圈，且本圈已用时间 >= 上一圈时间的
 * APPROACH_TRIGGER_PCT%。用“时间占比”而非距离，是因为没有编码器，
 * 圈时长是最可靠的里程代理（同一圈速下误差约 ±几个百分点）。
 */
static int16_t speed_target(uint32_t now, uint8_t fwd)
{
    uint8_t  final_lap = 0;

    if (fwd) {
        final_lap = (s_fwd_cnt == (uint8_t)(TARGET_FWD - 1u)) ? 1u : 0u;
    } else {
        final_lap = (s_rev_cnt == (uint8_t)(TARGET_REV - 1u)) ? 1u : 0u;
    }

    if (final_lap) {
        uint32_t ref = (s_lap_ref > 0u) ? s_lap_ref : LAP_GUESS_MS;
        uint32_t el  = now - s_lap_t0;
        if ((uint64_t)el * 100u >= (uint64_t)ref * APPROACH_TRIGGER_PCT) {
            return SPEED_APPROACH;
        }
    }
    return SPEED_CRUISE;
}

/** 进入掉头状态：先刹停，等车身停稳再旋转（uturn() 负责动作）。 */
static void start_uturn(uint32_t now)
{
    motor_brake();
    s_turn_phase = 0;
    s_turn_t0    = now;
    go(ST_UTURN, now);
}

/** Start braking on the crossing tick, before any further steering output. */
static void start_stop(uint32_t now)
{
    s_stop_v  = s_base;
    s_stop_t0 = now;
    if (s_one_lap_stop) {
        motor_brake();
        run_timer_stop(now);
        dbg_printf("lap_stop m=%u ms=%u\n", (unsigned)IR_CROSS_MASK,
                   (unsigned)run_timer_elapsed_ms(now));
        display_show_time(run_timer_elapsed_ms(now));
        display_show_status("STOP");
        s_base = 0;
        s_pwm_l = 0;
        s_pwm_r = 0;
    }
    go(ST_STOP, now);
}

/**
 * 按掩码算左右轮指令（纯查表：不含速度、不含计时）。
 *
 * 正式流程的 run() 和调试模式的 run_simple() 共用这一张表，
 * 两边转向行为永远一致，不会出现“改了 A 忘了 B”。
 *
 * @param base 基础速度（两轮同速时的值）
 * @param mask 三路掩码（0x00 全白 / 0x07 全黑都会走“直行”分支）
 * @param err  归一化误差，只在 default 的 PD 兜底分支用到
 * @param d_pair   两侧探头同时压线时的差速量（0x03/0x06）
 * @param d_single 只剩外侧一个探头时的差速量（0x01/0x04）
 *
 * 差速量做成参数，是因为基础速度不同时需要的差速也不同：
 * 正式流程 base=650 用 260/380；调试模式 base=500 用同比缩小的 200/290，
 * 这样两种模式的转弯曲率接近，不会因为降速把方向打得过头。
 */
static void steer_mask(int16_t base, uint8_t mask, int8_t err,
                       int16_t d_pair, int16_t d_single,
                       int16_t *pl, int16_t *pr)
{
    int16_t l = base;
    int16_t r = base;

    switch (mask) {
    case 0x03u:     /* 线偏左：左轮慢、右轮快 -> 左转 */
        l = (int16_t)(base - d_pair);
        r = (int16_t)(base + d_pair);
        break;
    case 0x06u:     /* 线偏右：右轮慢、左轮快 -> 右转 */
        l = (int16_t)(base + d_pair);
        r = (int16_t)(base - d_pair);
        break;
    case 0x01u:     /* 只剩左探头：急左转 */
        l = (int16_t)(base - d_single);
        r = (int16_t)(base + d_single);
        break;
    case 0x04u:     /* 只剩右探头：急右转 */
        l = (int16_t)(base + d_single);
        r = (int16_t)(base - d_single);
        break;
    case 0x00u:     /* 全白：丢线，直行找线 */
    case 0x02u:     /* 居中：只有中间探头压线 -> 两轮同速直行 */
    case 0x05u:     /* 左右黑、中间白：跨线间隙/居中态 -> 也必须直行，不能打舵 */
    case 0x07u:     /* 十字：直行通过 */
        break;
    default: {      /* 意料外的掩码：PD 兜底 */
        int16_t turn = lf_step(err);
        l = (int16_t)(base - turn);
        r = (int16_t)(base + turn);
        break;
    }
    }

    *pl = l;
    *pr = r;
}

/**
 * 调试模式转向：只看左右两个探头，谁的边压到黑线就往哪边打舵，
 * 中间探头什么状态都不影响判断。
 *
 *   左黑（0x01 / 0x03）      -> 左转：左轮 = SPEED_DEBUG_SLOW，右轮 = SPEED_DEBUG_FAST
 *   右黑（0x04 / 0x06）      -> 右转：左轮 = SPEED_DEBUG_FAST，右轮 = SPEED_DEBUG_SLOW
 *   三路全黑（0x07，十字）    -> 直行通过（同时由 cross_update 计圈）
 *   其他（0x00 全白 / 0x02 居中 / 0x05 左右同时黑）-> 直行 = SPEED_DEBUG
 *
 * 为什么转弯不用 base±差速，而是给死值：
 *   慢轮太低会掉进电机启动死区（实测 45% 就转不动，等于单轮驱动、原地打滑），
 *   快轮太高又会让进弯速度太快、切不过去。所以直接把“能转得动的慢轮速度”
 *   和“进弯能接受的快轮速度”写成两个常量，调车时只调这两个数，含义最直观。
 *
 * 0x05 单列出来直行：左右同时压黑，方向判断不出来，硬打舵只会来回甩；
 * 这种掩码只在跨宽黑区/胶带边缘时闪现几个周期，直行过去最稳。
 */
static void steer_debug(uint8_t mask, int16_t *pl, int16_t *pr)
{
    int16_t l = (int16_t)SPEED_DEBUG;
    int16_t r = (int16_t)SPEED_DEBUG;
    uint8_t blk_l = (uint8_t)(mask & (1u << IR_L));   /* 左探头压黑 */
    uint8_t blk_r = (uint8_t)(mask & (1u << IR_R));   /* 右探头压黑 */

    if (mask == (uint8_t)IR_CROSS_MASK) {
        /* 十字：保持直行 */
    } else if (blk_l && !blk_r) {
        if (mask & (1u << IR_C)) {
            /* 左 + 中压黑：线刚开始偏左，内轮差速 + 外轮满速 */
            l = (int16_t)SPEED_DEBUG_SLOW;
            r = (int16_t)SPEED_DEBUG_FAST;
        } else {
            /* 只剩左探头：线已偏出，内轮反转急左转 */
            l = (int16_t)SPEED_DEBUG_HARD_SLOW;
            r = (int16_t)SPEED_DEBUG_HARD_FAST;
        }
    } else if (blk_r && !blk_l) {
        if (mask & (1u << IR_C)) {
            /* 中 + 右压黑：线刚开始偏右，内轮差速 + 外轮满速 */
            l = (int16_t)SPEED_DEBUG_FAST;
            r = (int16_t)SPEED_DEBUG_SLOW;
        } else {
            /* 只剩右探头：线已偏出，内轮反转急右转 */
            l = (int16_t)SPEED_DEBUG_HARD_FAST;
            r = (int16_t)SPEED_DEBUG_HARD_SLOW;
        }
    } else {
        /* 其余全部直行 */
    }

    *pl = l;
    *pr = r;
}

/**
 * 调试模式的一拍：直行 SPEED_DEBUG、转弯 SLOW/FAST，没有软启动、没有斜坡、
 * 没有故障判定。记圈与掉头在 step() 的 ST_RUN_FWD 里做（这里只负责输出）。
 */
static void run_simple(uint8_t mask)
{
    int16_t l;
    int16_t r;

    s_base = (int16_t)SPEED_DEBUG;      /* 直行基准速度（遥测/掉头停车也用它） */

    if (mask == 0u) {
        mask = (uint8_t)(1u << IR_C);   /* 丢线按“居中”处理：继续直行找线 */
    }

    steer_debug(mask, &l, &r);
    out_pwm_range(l, r, -1000);
}

/* K1 按键扫描已移除：当前调试模式改为“上电即跑”，正式流程是定时自动起步，
 * 两边都不需要按键。board.c 的 key_pressed() 仍保留，需要时可直接用。 */

/**
 * 跑圈中的一个控制周期。
 * @param now 当前 ms
 * @param err 归一化线误差（-100..100）
 * @param ev  十字事件（1=刚压上十字）
 * @param fwd 1=正向段，0=反向段
 *
 * 优先级：丢线故障 > 单圈超时故障 > 十字计圈 > 正常循迹。
 * 过十字时强制直行（不跟线转向），因为十字处传感器瞬间可能“全黑”；
 * 盘面只有一个十字，计满一圈后由调用方切掉头或停车。
 */
static void run(uint32_t now, int8_t err, uint8_t ev, uint8_t mask, uint8_t fwd)
{
    /* 丢线处理：刚离开线（< LOST_MS）按“线在中间”直行，不急着打方向；
     * 持续丢线超过 LOST_FWD_MS 才判真脱轨报故障 2，否则一直直行找线。 */
    if (mask == 0u) {
        err = 0;
        mask = (uint8_t)(1u << IR_C); /* all-white input: keep searching straight */
        if (s_lost_ms >= LOST_FWD_MS) {
            fault(2, now);
            return;
        }
    }
    if ((uint32_t)(now - s_lap_t0) > LAP_TIMEOUT_MS) {
        fault(3, now);            /* 单圈超时 */
        return;
    }

    if (ev) {
        uint32_t lap = now - s_lap_t0;
        if (lap >= 1000u) {
            s_lap_ref = lap;      /* 更新“一圈用时”，供末圈降速 */
        }
        s_lap_t0 = now;

        if (fwd) {
            s_fwd_cnt++;
            if (s_fwd_cnt >= TARGET_FWD) {
                start_uturn(now);             /* 正向 2 圈到点：原地掉头 */
                return;
            }
        } else {
            s_rev_cnt++;
            if (s_rev_cnt >= TARGET_REV) {
                start_stop(now);              /* 逆时针 2 圈到点：起点停车 */
                return;
            }
        }

        /* 十字上直行通过，不跟线转向（仍走 out_pwm，保留右轮补偿） */
        out_pwm(s_base, s_base);
        return;
    }

    /* 速度斜坡：起步 SOFT_START_MS 线性爬升，之后每周期最多变 SPEED_SLEW */
    {
        int16_t  target = speed_target(now, fwd);
        uint32_t el     = now - s_enter;

        if (el < SOFT_START_MS) {
            s_base = (int16_t)((int32_t)target * (int32_t)el / (int32_t)SOFT_START_MS);
        } else if (s_base < target) {
            s_base = (int16_t)((s_base + SPEED_SLEW < target) ? (s_base + SPEED_SLEW) : target);
        } else if (s_base > target) {
            s_base = (int16_t)((s_base - SPEED_SLEW > target) ? (s_base - SPEED_SLEW) : target);
        } else {
            /* 已到位 */
        }
    }

    /* 差速输出：查表得到左右轮指令，再统一出口输出 */
    {
        int16_t l;
        int16_t r;

        steer_mask(s_base, mask, err,
                   (int16_t)APP_STEER_DELTA, (int16_t)APP_STEER_FAST_DELTA,
                   &l, &r);
        out_pwm(l, r);      /* 限幅 + MOTOR_TRIM 补偿 + 写电机 + 遥测 */
    }
}

/**
 * 原地掉头（要求3）。
 * 阶段0：先抱死让车停稳 TURN_SETTLE_MS，避免带着惯性旋转；
 * 阶段1：左轮后退、右轮前进（逆时针原地转），持续 TURN_MS 后滑行，
 *        清十字状态/滤波，进入反向跑圈；
 * 全程超过 TURN_TIMEOUT_MS 未完成则报故障 4。
 *
 * 两轮速度：正式流程用 TURN_PWM(450)；调试模式用 SPEED_DEBUG(700) ——
 * 原来 450 已经是电机启动死区附近，原地转顶着地面摩擦经常“嗡嗡不转”，
 * 结果一直耗到超时判故障 4；提到和直行同速才转得动。
 * 转角时间是开环的（没有编码器），速度一改，同样的 ms 转过的角度就变了，
 * 所以调试模式单独用 DEBUG_TURN_MS。
 */
static void uturn(uint32_t now)
{
    uint16_t turn_ms  = (uint16_t)TURN_MS;
    int16_t  turn_pwm = (int16_t)TURN_PWM;

    if (s_debug_mode) {
        turn_ms  = (uint16_t)DEBUG_TURN_MS;
        turn_pwm = (int16_t)SPEED_DEBUG;
    }

    if (s_turn_phase == 0) {
        motor_brake();
        if (now - s_enter >= TURN_SETTLE_MS) {
            s_turn_phase = 1;
            s_turn_t0    = now;
        }
    }

    if (s_turn_phase == 1) {
        if (s_debug_mode) {
            /* 掉头中 LED 100ms 快闪：和“常亮=在跑”区分开，
             * 真车上一眼就能看出到底有没有进掉头 */
            led_set((((now - s_turn_t0) / 100u) & 1u) ? 1 : 0);
        }
        if (now - s_turn_t0 < (uint32_t)turn_ms) {
            /* 左轮后退、右轮前进：逆时针旋转 */
            motor_set((int16_t)(-turn_pwm), turn_pwm);
        } else {
            motor_coast();
            cross_disarm(&s_cross);
            lf_reset();
            s_base    = 0;
            s_rev_cnt = 0;
            s_lost_ms = 0;        /* 掉头时车已离线的计时不能带进反向段 */
            s_lap_t0  = now;
            go(ST_RUN_REV, now);
            return;
        }
    }

    if ((uint32_t)(now - s_enter) > TURN_TIMEOUT_MS) {
        fault(4, now);            /* 掉头超时 */
    }
}

/** One-lap mode skips the ramp and retains braking after the hold interval. */
static void stop_step(uint32_t now)
{
    uint32_t el = now - s_stop_t0;
    uint32_t ramp_ms = s_one_lap_stop ? 0u : BRAKE_RAMP_MS;

    if (el < ramp_ms) {
        int32_t v = (int32_t)s_stop_v * (int32_t)(ramp_ms - el)
                    / (int32_t)ramp_ms;
        motor_set((int16_t)v, (int16_t)v);
    } else if (el < ramp_ms + BRAKE_HOLD_MS) {
        motor_brake();
    } else {
        if (!s_one_lap_stop) {
            motor_coast();
            run_timer_stop(now);
            display_show_time(run_timer_elapsed_ms(now));
            display_show_status("STOP");
        }
        s_base = 0;
        s_pwm_l = 0;
        s_pwm_r = 0;
        led_set(1);
        beep_set(1);
        go(ST_DONE, now);
    }
}

/**
 * 故障指示：LED 按 250ms 节拍闪烁，每个周期亮 s_fault 次
 * （故障1=自检低压/2=丢线/3=单圈超时/4=掉头超时/5=预留）。
 * 周期 = s_fault+2 个节拍，例如故障2：每 8 个节拍周期亮 2 次。
 */
#if !SELF_TEST_MODE
static void fault_led(uint32_t now)
{
    uint32_t period = (uint32_t)s_fault + 2u;
    uint32_t p      = (now / 250u) % period;
    led_set(p < s_fault);
}
#endif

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
    f.rev_cnt = (uint32_t)s_rev_cnt;
    f.battery_mv = battery_mv();
    f.fault   = (uint32_t)app_fault_code();

    telemetry_task(now, &f);

    if ((int32_t)(now - s_disp_next) >= 0) {
        s_disp_next = now + TELEMETRY_PERIOD_MS;
        display_show_time(run_timer_elapsed_ms(now));
    }
    /* 运行中只刷顶部时间（脏列少、阻塞短），中部遥测行留到停车/非运行态再刷，
     * 避免每秒约 9ms 的 I2C 阻塞打断高速转弯控制。 */
    if (s_state != ST_RUN_FWD && s_state != ST_RUN_REV && s_state != ST_UTURN &&
        (int32_t)(now - s_read_next) >= 0) {
        s_read_next = now + OLED_READINGS_PERIOD_MS;
        display_show_readings(run_timer_elapsed_ms(now), &f);
    }
}

/**
 * 一个控制周期的总调度（每 5ms 一次）。
 * 先统一采样传感器并维护丢线计时，再按状态分派，最后发遥测。
 * 状态机只在这里被推进，因此同一时刻只有一个状态在动作，不存在并发问题。
 */
static void step(uint32_t now)
{
    uint8_t mask = ir_mask();
    uint8_t raw  = (mask == (uint8_t)IR_CROSS_MASK) ? 1u : 0u;
    int8_t  err  = ir_error();
    uint8_t ev   = s_one_lap_stop ? 0u : cross_update(&s_cross, raw, now);

    /* 丢线计时：本周期没看到线就累加（封顶 LOST_FWD_MS），看到线立即清零 */
    if (mask == 0u) {
        if (s_lost_ms < LOST_FWD_MS) {
            s_lost_ms += (uint16_t)CONTROL_PERIOD_MS;
        }
    } else {
        s_lost_ms = 0;
    }

    switch (s_state) {
    case ST_INIT:
        /* 自检：等电池采样稳定，低于阈值报故障1。
         * 调试模式：INIT 期间蜂鸣器常响（上电提示音），自检完直接全速起跑，
         *           不认任何按键、不等待；
         * 正式流程：进入 ST_ARM 做 5s 倒计时。 */
        if (s_debug_mode) {
            beep_set(1);
        }
        if (now - s_enter >= INIT_MS) {
            /* 只有读数落在“合理电池区间”才做低压保护：电池分压没接/悬空时
             * ADC 读到 0 附近，不能据此判低压，否则台面用 USB 调试时永远起不来。
             * 真接电池时读数应在 9~13V，低于 10.8V 才报故障1 */
            uint16_t mv = battery_mv();
            if (mv >= 3000u && mv < BAT_LOW_MV) {
                fault(1, now);
            } else if (s_debug_mode && !s_one_lap_stop) {
                /* Legacy debug mode: line-follow immediately, timer waits for K1. */
                enter_run_fwd(now);
                display_show_status("GO");
            } else {
                s_key_hold = 0;       /* 进等待前清掉残留按键计数 */
                go(ST_ARM, now);
            }
        }
        break;

    case ST_ARM:
        /* 等待启动键：K1（PA0）稳定按下 KEY_DEBOUNCE_MS 即起步并同拍起表。
         * 单圈模式下必须等按键，不再超时自动起步；非单圈流程保留
         * START_DELAY_MS 自动起步作为台面调试兜底。 */
        if (s_one_lap_stop) {
            beep_set(0);              /* 等待按键期间不持续鸣叫 */
        } else {
            beep_set(1);
        }
        led_set((((now - s_enter) / 500u) & 1u) ? 1 : 0);
        if (key_start_pressed()) {
            if (s_key_hold < ARM_KEY_TICKS) {
                s_key_hold++;
            }
            if (s_key_hold >= ARM_KEY_TICKS) {
                start_run(now);
                break;
            }
        } else {
            s_key_hold = 0;
        }
        if (!s_one_lap_stop && (now - s_enter >= START_DELAY_MS)) {
            start_run(now);
        }
        break;

    case ST_RUN_FWD:
        if (s_one_lap_stop) {
            if (raw) {
                s_clear_started = 0u;
                if (s_finish_armed &&
                    (uint32_t)(now - s_run_t0) >= ONE_LAP_MIN_MS) {
                    s_fwd_cnt++;
                    start_stop(now);
                    break;
                }
            } else if (!s_finish_armed) {
                /* 离开全黑（或本来就不在全黑）后必须连续 CROSS_REARM_MS
                 * 非全黑才武装，避免起点胶带边缘抖动导致一起步就停车。 */
                if (!s_clear_started) {
                    s_clear_started = 1u;
                    s_clear_t0 = now;
                } else if ((uint32_t)(now - s_clear_t0) >= CROSS_REARM_MS) {
                    s_finish_armed = 1u;
                }
            }
        }
        if (s_debug_mode) {
            led_set(1);               /* LED 常亮 = 正在跑 */
            /* Legacy debug mode permits K1 to start the single-run timer. */
            if (!s_one_lap_stop && key_start_pressed()) {
                if (s_key_hold < ARM_KEY_TICKS) {
                    s_key_hold++;
                }
                if (s_key_hold >= ARM_KEY_TICKS) {
                    run_timer_start(now);
                    display_show_status("RUN");
                }
            } else {
                s_key_hold = 0;
            }
            if (ev) {
                s_fwd_cnt++;
                if (s_dbg_uturn &&
                    s_fwd_cnt >= (uint8_t)DEBUG_UTURN_LAPS) {
                    start_uturn(now);  /* 圈数到点：刹停 -> 原地掉头 */
                    break;
                }
            }
            run_simple(mask);
        } else {
            run(now, err, ev, mask, 1u);
        }
        break;

    case ST_UTURN:
        uturn(now);
        break;

    case ST_RUN_REV:
        if (s_debug_mode) {
            (void)ev;
            run_simple(mask);         /* 调试模式不会进这个状态，保留仅为编译完整 */
        } else {
            run(now, err, ev, mask, 0u);
        }
        break;

    case ST_STOP:
        stop_step(now);
        break;

    case ST_DONE:
        /* One-lap mode leaves the short-circuit brake output latched. */
        if (!s_one_lap_stop) {
            motor_coast();
        }
        led_set(1);
        /* 停稳后蜂鸣器再响 BEEP_DONE_MS（5s），之后静音 */
        beep_set((now - s_enter) < BEEP_DONE_MS ? 1 : 0);
        break;

    case ST_FAULT:
#if SELF_TEST_MODE
        /* 故障态转电机自检：不用重新烧录就能判断电机/驱动/接线是否正常。
         * 进入后不返回，循环 8s；串口 bat= 只在电机不出力的相位有值。 */
        selftest_run();
#else
        fault_led(now);
#endif
        break;

    default:
        break;
    }

    telemetry_report(now, mask, err);
}

/* ---------------- 对外接口 ---------------- */

/** 初始化：复位全部状态变量，传感器/十字/遥测归零，进入 ST_INIT。 */
void app_init(void)
{
    motor_coast();
    beep_set(0);
    lf_reset();
    cross_init(&s_cross);

    s_fault    = 0;
    s_lost_ms  = 0;
    s_base     = 0;
    s_pwm_l    = 0;
    s_pwm_r    = 0;
    s_fwd_cnt  = 0;
    s_rev_cnt  = 0;
    s_finish_armed = 0u;
    s_clear_started = 0u;
    s_clear_t0 = 0u;
    s_run_t0 = 0u;
    s_lap_ref  = LAP_GUESS_MS;
    s_turn_phase = 0;
    s_key_hold = 0;

    {
        uint32_t now = millis();
        s_next   = now;
        s_lap_t0 = now;
        s_disp_next = now;
        s_read_next = now + OLED_READINGS_PERIOD_MS;
        telemetry_init(now);
        display_init();           /* I2C 已在 board_init() 里就绪 */
        run_timer_reset();
        display_show_time(0u);    /* 上电即显示 00.000 */
        display_show_status("READY");
        go(ST_INIT, now);
    }

    led_set(0);
}

/** 主循环调用：非阻塞；未到 5ms 直接返回，到点执行一个控制周期。 */
void app_tick(void)
{
    uint32_t now = millis();

    /* 有符号差值比较，处理 millis() 回绕；s_next 还没到就退出 */
    if ((int32_t)(now - s_next) < 0) {
        return;
    }

    s_next += CONTROL_PERIOD_MS;
    if ((int32_t)(now - s_next) > 50) {   /* 调度被打断过（如中断过长），重新对齐 */
        s_next = now + CONTROL_PERIOD_MS;
    }

    step(now);

}

/** 供调试/显示当前状态。 */
app_state_t app_state(void)
{
    return s_state;
}

/** 供调试读取最近故障码（0=无故障）。 */
uint8_t app_fault_code(void)
{
    return s_fault;
}

/** 供调试读取已计圈数（与串口 f= 同源）。 */
uint8_t app_fwd_laps(void)
{
    return s_fwd_cnt;
}
