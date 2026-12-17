/**
 * @file    config.h
 * @brief   寻迹小车全局配置：流程、时间、速度、PD、十字、停车、故障阈值。
 *
 * 使用约定
 * --------
 * 1. 标定时**只改这个文件**，不要动 motor/app 里的逻辑；
 * 2. 本文件不包含任何 MCU 头文件，逻辑层（motor/ir_sensor/lf/lap/app）
 *    在 PC 上也能编译，方便 tests/ 里跑仿真；
 * 3. 每个宏后面写了取值依据，换场地/换电池时按注释重新标定。
 */
#ifndef CONFIG_H
#define CONFIG_H

/* ===================== 0. 测试程序开关 =====================
 * SELF_TEST_MODE = 1 ：编译“电机 + 红外模块自检”程序（Core/Src/selftest.c），
 *                      上电即按 8 秒节拍转电机、打印三路红外，不跑循迹流程；
 *                      另外：正常流程进 FAULT 后会自动转入同一套自检（不返回），
 *                      这样看到 st=7 时不用改开关重烧，就能判断电机/驱动好不好。
 * SELF_TEST_MODE = 0 ：正常跑车程序。
 *
 * 用法：改 1 -> Keil 重新编译（BH-F103.hex）-> FlyMcu 烧录 -> 车轮架空上电观察；
 *       测完务必改回 0 再编译烧录，否则正式比赛一上电就在原地转。
 */
#ifndef SELF_TEST_MODE
#define SELF_TEST_MODE    0
#endif

/* ============ 0.5 调试模式：上电直接循迹（当前使用） ============
 * 下列计圈/掉头行为适用于 ONE_LAP_STOP_ENABLE=0。
 * 默认单圈停车模式下，调试模式同样先进入 ST_ARM 等 K1 按下再起步并同时计时，
 * 不再超时自动起步；离开起点后需连续非全黑才开始计数，详见第 14 节。
 * 1 = 调试模式（默认）：循迹转向用调试参数，不认 K1 计时（单圈模式除外）。
 *       - 上电先做 INIT_MS 自检（蜂鸣器常响当作上电提示音），到点直接起跑；
 *       - 基础速度 SPEED_DEBUG（当前 850 = 85% 占空比），没有软启动、没有斜坡；
 *       - 转向看左右两个探头：两路压线用 SLOW/FAST 差速，只剩外侧一路用 HARD_SLOW/HARD_FAST 急转；
 *       - 三路全黑（十字）直行通过，**读到全黑立即计一圈**（CROSS_BLACK_MS=0，无时间门槛）；
 *       - 全白、居中、左右同时黑一律直行，丢线不停车、不报故障；
 *       - 计满 DEBUG_UTURN_LAPS（2）圈后刹停并原地掉头，之后继续循迹；
 *         （DEBUG_UTURN_ENABLE=0 时这一步关闭，纯循迹不掉头 —— master 用这个）
 *       - 没有按键停车，要停只能断电。
 * 0 = 正式流程：5s 延时 -> 正向 2 圈 -> 原地掉头 -> 反向 2 圈 -> 起点停。
 *     （课程/比赛要出完整流程时把它改回 0，其余代码不用动。）
 */
#ifndef DEBUG_FULL_SPEED
#define DEBUG_FULL_SPEED       1
#endif

#define SPEED_DEBUG            900u    /* 调试模式直行速度（千分比：900=90% 占空比），以 5cm 停车为准可试 900~1000 */
#define KEY_HOLD_MS            20u     /* K1 消抖（当前流程不用按键，留作以后加回来） */

/* 调试模式转弯时的两轮速度（只在 steer_debug 里用，直行不看这些）。
 * 分两档：
 *   两路压黑（0x03/0x06，线刚开始偏）：内轮 500 + 外轮 1000 温和差速修正，
 *   避免内轮完全停转造成直道左右摆头；
 *   只剩外侧一路（0x01/0x04，线已经偏出去）：内轮反转（负值）+ 外轮 1000，
 *   主动反打形成原地急转，转弯半径最小、响应最快。
 * 调法：
 *   弯道切不过去 -> 把 HARD_SLOW 负得更狠（-600 -> -800 -> -1000）；
 *   进弯甩尾/画龙 -> HARD_SLOW 调回 -400~-500，或把 SLOW 提到 550~600；
 *   直道左右摇头 -> 增大 SLOW 到 550~600，或把 SPEED_DEBUG 降 30~50。 */
#define SPEED_DEBUG_SLOW           500     /* 转弯慢轮（0x03/0x06）：温和差速防摆头 */
#define SPEED_DEBUG_FAST           1000u   /* 转弯快轮（0x03/0x06） */
#define SPEED_DEBUG_HARD_SLOW      (-600)  /* 只剩单侧探头急转时内轮：负值=反转反打 */
#define SPEED_DEBUG_HARD_FAST      1000u   /* 只剩单侧探头急转时外轮 */

/* 调试模式要不要自动掉头：
 *   0 = **只循迹**（master 采用）：十字照常计数，但只用于串口 f= 显示，
 *       永远不掉头、不反向，车会一直沿着线跑。
 *       掉头动作在 turn-test 分支单独标定，等两边的参数都定下来再合并。
 *   1 = 计满 DEBUG_UTURN_LAPS 圈后刹停 + 原地掉头，之后反向循迹。 */
#ifndef DEBUG_UTURN_ENABLE
#define DEBUG_UTURN_ENABLE        0
#endif

/* 调试模式跑几圈掉头：十字每计到这么多圈，就刹停 + 原地掉头一次，
 * 之后继续循迹（反向不再计圈、不再掉头）。只在 DEBUG_UTURN_ENABLE=1 时生效。 */
#define DEBUG_UTURN_LAPS          2u     /* 2 圈后掉头 */

/* 调试模式原地掉头的旋转时间（开环，没有编码器测角度）。
 * 旋转速度 = SPEED_DEBUG(700)，实测原地转 800ms 大约就是 180°：
 *   掉头后车头还歪着 / 明明转了一下又继续原方向跑 -> 加大，每次 100ms；
 *   转成 200°+ 明显转过头 -> 减小，每次 100ms。
 * 调试时可先把 DEBUG_UTURN_LAPS 临时改成 1，第一圈过胶带就能验证，
 * 不用等两圈。 */
#define DEBUG_TURN_MS             800u   /* 掉头旋转时长 */


/* ===================== 1. 流程（固定，不设切换） ===================== */
/*
 * 需求：起步延时 5s -> 正向 2 圈 -> 原地掉头 -> 逆时针 2 圈 -> 起点停，
 *       停稳后车头前端到起始位（十字横线中心）不超过 5cm。
 * 流程与圈数都固定；要调整只改下面两个常量，不再有运行期/编译期模式切换。
 *
 * 注意：下面第 0.5 节的 DEBUG_FULL_SPEED=1 时，本节这套流程整体不生效，
 *       改成“上电即按 SPEED_DEBUG 循迹，记圈但不停车，计满 DEBUG_UTURN_LAPS 圈掉头一次”。
 */
#define TARGET_FWD             2u      /* 正向（顺时针）圈数 */
#define TARGET_REV             2u      /* 掉头后反向（逆时针）圈数 */

/* ===================== 2. 时间（ms） ===================== */
#define INIT_MS                500u    /* 上电自检：等电池采样稳定、外设就绪 */
#define START_DELAY_MS         5000u   /* 要求1：停在起点十字上延时 5s 再起步 */
#ifndef CONTROL_PERIOD_MS
#define CONTROL_PERIOD_MS      2u      /* 控制周期 2ms -> 500Hz，提高过弯纠偏及时性 */
#endif
#define TELEMETRY_PERIOD_MS    100u    /* 串口遥测周期：100ms 一行，够看曲线又不刷屏 */
#define SOFT_START_MS          300u    /* 起步软启动时长：PWM 从 0 线性升到巡航值 */
                                       /* 作用：防止起步瞬间打滑、车头偏出线 */

/* ===================== 3. 速度（千分比，1000 = 100% 占空比） ===================== */
/*
 * PWM 频率 10kHz（见 PWM_ARR），周期 100us；5ms 控制周期内约 50 个 PWM 周期，
 * 所以电机实际是“平均电压”调速，档位细分到 1/1000 足够。
 */
#define SPEED_CRUISE           650     /* 巡航基础速度：12V 下约 7.2V 平均电压 */
#define SPEED_APPROACH         380     /* Low speed for final-lap stopping calibration. */
#define APP_STEER_DELTA        260     /* At cruise 650, paired sensors command 390/910. */
#define APP_STEER_FAST_DELTA   380     /* Differential for a single outer sensor. */
#define SPEED_START_STEP       10      /* 起步爬升步长：300ms 内从 0 到 600（=10/拍） */
#define SPEED_BRAKE_STEP       40      /* 停车收油步长：80ms 从 ~600 收到 0（=40/拍） */
#define SPEED_SLEW             12      /* 每 5ms 基础速度最大变化量（12/1000） */
                                       /* 取值依据：从 600 降到 380 用约 18 个周期（90ms）， */
                                       /* 肉眼不点头；太小降速慢会冲过停车点 */

/* ===================== 4. 循迹 PD（Q8 定点：系数 = 值 / 256） ===================== */
/*
 * 误差 err 来自 ir_sensor：-100..+100（线在左为正）。
 * turn = (Kp*err + Kd*d_err) >> 8，再限幅到 ±LF_TURN_LIMIT。
 * 实际等效增益：LF_KP/256 ≈ 5.1，LF_KD/256 ≈ 2.0（先纯 P，再逐步加 D）。
 */
#define LF_KP                  1300    /* Kp ≈ 5.1；偏硬会摆头，偏软切不了弯 */
#define LF_KD                  500     /* Kd ≈ 2.0；抑制过弯超调，过大在 5ms 采样下抖 */
#define LF_TURN_LIMIT          700     /* 转向量限幅：base=600 时最多把一侧压到 -100 */
#define LF_D_LIMIT             20      /* 微分项限幅：防止单帧噪声把 D 项放大 */

/* ===================== 5. 十字（计圈）检测（lap_counter.c） =====================
 *
 * 这条赛道上只有 A 处贴了一段横跨车道线的黑胶带，整条车道线本身也是黑的，
 * 所以“三路同时全黑”（m=7）只在压过 A 时出现，这是唯一的计圈特征。
 *
 * 两个参数各管一头：
 *   CROSS_BLACK_MS  去抖门槛。现在取 0 = **读到三路全黑的那一拍立刻计一圈**，
 *                   不做任何“黑够久才算”的过滤（车斜着过胶带时重叠时间很短，
 *                   加时间门槛反而容易漏计）。代价是单拍干扰也会计，
 *                   但这台车三路同时被干扰的概率极低。
 *   CROSS_REARM_MS  计数后要“离开多久”才能计下一次。注意代码要的**不是全白**，
 *                   而是“不再是三路全黑”——车一压回车道线（m=2）就算离开了十字，
 *                   所以在这条全黑车道的赛道上也能正常复位，不会卡在只计 1 圈。
 *                   这一条仍然保留，否则车在胶带上多停几拍就会连计好几圈。
 */
#define CROSS_BLACK_MS         0u      /* 0 = 检测到全黑立即计一圈，无时间门槛 */
#define CROSS_REARM_MS         150u    /* 多圈计数器离开全黑后重新武装的时长 */

/* ===================== 6. 停车（要求2/3 的 5cm 判据） ===================== */
/*
 * 默认单圈模式直接短路制动，BRAKE_HOLD_MS 后提示完成并持续制动。
 * ONE_LAP_STOP_ENABLE=0 时，先按 BRAKE_RAMP_MS 斜坡收油，再短路制动
 * BRAKE_HOLD_MS，最后滑行。
 */
#define BRAKE_RAMP_MS          80u     /* PWM 斜坡收油时长 */
#define BRAKE_HOLD_MS          220u    /* 短路制动保持时长 */
#define APPROACH_TRIGGER_PCT   65u     /* 末圈走过预计圈时的 65% 开始降速 */
                                       /* Calibrate by measuring the front-to-cross distance on the car. */
                                       /* Increase this threshold to start deceleration earlier. */

/* ===================== 7. 掉头（要求3） ===================== */
/*
 * 十字上没有线可跟，掉头只能开环定时：先停 150ms 让车稳住，
 * 再左右轮差速反转 800ms 转约 180°，最后滑行半秒。
 * 地面摩擦不同会差几度，换场地要复核 TURN_MS。
 */
#define TURN_SETTLE_MS         150u    /* 掉头前停稳时间 */
#define TURN_PWM               450     /* 差速旋转占空比：太低转不动，太高冲过头 */
#define TURN_MS                800u    /* 旋转时间，按 180° 标定（转少了就加） */
#define TURN_TIMEOUT_MS        1400u   /* 整个掉头阶段超时 -> 故障码 4 */

/* ===================== 8. 故障阈值 ===================== */
#define LOST_MS                120u    /* 三路全白持续 120ms -> 丢线，改为“保持直行” */
#define LOST_FWD_MS            2000u   /* 连续丢线超过 2s 仍未找回线 -> 故障码 2（真正脱轨才停） */
                                       /* 120ms > 控制周期 5ms*24，足够滤掉短暂白线 */
#define LAP_TIMEOUT_MS         45000u  /* 单圈超时：正常一圈 ~15s，45s 还没到十字判故障3 */
#define LAP_GUESS_MS           15000u  /* 首圈圈时估计：末圈降速的参考值，跑完一圈自动更新 */
#define BAT_LOW_MV             10800u  /* 3S 锂电保护点：3.6V/cell * 3 = 10.8V */
#define BAT_ADC_DIV            6u      /* PC1 分压比：(100k+20k)/20k = 6 */
                                       /* 满电 12.6V -> ADC 2.1V，在 3.3V 量程内 */

/* ===================== 9. 电机 / PWM ===================== */
/*
 * MOTOR_*_SIGN 用来纠正左右电机镜像安装造成的方向相反；
 * 不要靠交换电机线来凑，否则以后换线就乱。
 */
#define MOTOR_L_SIGN           (+1)    /* 实测反了改成 -1 */
#define MOTOR_R_SIGN           (+1)
/* 实测“左转指令车却右转”（两路电机通道接反）时填 1：
 * 在 motor_set 里交换左右通道输出，直行不受影响，所有转向模式一并纠正。
 * 若把 L298N OUT1/2 与 OUT3/4 线对调后，可改回 0。 */
#ifndef MOTOR_LR_SWAP
#define MOTOR_LR_SWAP          1
#endif

/* 直行补偿（两轮个体差异）：两轮给同一个占空比，实际转速往往不一样
 * （电机个体、齿轮箱、轮胎直径、L298N 两路压降），车就会自己跑偏。
 * 做法：把右轮指令整体加上这个值，单位与 PWM 相同（1000=满速）。
 *   车直行时往「右」偏 -> 右轮转得慢/左轮快 -> 填正值（如 +40）把右轮抬起来；
 *   车直行时往「左」偏 -> 填负值（如 -40）把右轮压下去。
 * 先架空车看两轮转速差，再在赛道上按 2 米偏移量微调，一般 ±80 以内够用。
 * 0 = 不补偿（默认，和以前行为完全一致）。 */
#ifndef MOTOR_TRIM
#define MOTOR_TRIM             0
#endif

#define PWM_ARR                7199u   /* 72MHz / (7199+1) = 10kHz PWM */
                                       /* 10kHz 在人耳外，且电机电感能滤成直流 */

/* ===================== 10. 红外（TCRT5000，3 路） ===================== */
#define IR_NUM                 3
#define IR_L                   0       /* 最左探头，接 PA1 */
#define IR_C                   1       /* 中间探头，接 PA2 */
#define IR_R                   2       /* 最右探头，接 PA3 */
#define IR_ACTIVE_LOW          0       /* 当前模块 DO 压黑线=高电平、白地=低电平，填 0；
                                        * 若换回“压黑线=低电平”的模块改回 1。
                                        * 验证：车摆正、黑线压在中间探头上，看串口 m=
                                        *   读到 2  -> 极性正确；
                                        *   读到 5  -> 极性反了，把这里取反；
                                        *   读到 0  -> 红线/极性仍反，把这里取反后再看；
                                        *   读到 1/4 -> 左中右三根 DO 接反了，查 PA1/PA2/PA3。 */
#define IR_CROSS_MASK          0x07u   /* L|C|R 三路全黑 = 十字 */

/* ===================== 11. 板级 ===================== */
#define BOARD_CLOCK_HZ         72000000u  /* 72MHz；改时钟要同步改这里（串口分频用） */
/* 独立工程（SPL/寄存器）填 1：board.c 里自己定义 SysTick_Handler。
   CubeMX/HAL 工程填 0，并把 board_tick_1ms() 加到工程已有的 SysTick_Handler 里。 */
#ifndef BOARD_OWNS_SYSTICK
#define BOARD_OWNS_SYSTICK     1
#endif

/* ===================== 12. 蜂鸣器提示 ===================== */
/*
 * 蜂鸣器接 PC1（野火 MINI 底板：J7 31-32 跳帽盖好；与电位器 J7 1-2 跳帽只能二选一）。
 * MINI 底板经三极管驱动，默认低电平响（BEEP_ACTIVE_LOW=1）；
 * 若外接的是高电平触发的蜂鸣器模块，把这里改成 0。
 * 行为：ST_ARM 的 5s 倒计时连续响；进入 ST_DONE（停稳）后再连续响 BEEP_DONE_MS。
 */
#define BEEP_ACTIVE_LOW        1
#define BEEP_DONE_MS           5000u

/* ===================== 13. 题目二：OLED 与启动键 ===================== */
/*
 * 0.96 寸 SSD1306（128x64，I2C 四线），接 I2C1：PB6=SCL / PB7=SDA。
 * 地址默认 0x3C（模块背面丝印；个别模块是 0x3D，屏幕不亮就把这里改掉）。
 * 只做写（先发命令字节 0x00，再发数据字节 0x40），不读屏、不接 ACK 重试。
 */
#define OLED_I2C_ADDR          0x3Cu
#define OLED_I2C_HZ            400000u  /* I2C 快模式，36MHz APB1 下 CCR=30 */
#define OLED_READINGS_PERIOD_MS 1000u   /* 遥测行刷新周期：时间区仍按 100ms 刷新，遥测行放慢以减少 I2C 阻塞 */
#define KEY_DEBOUNCE_MS        20u      /* 板载 KEY1（PA0）消抖窗口 */

/* ===================== 14. 单圈黑十字停车 ===================== */
/* 1：等待启动键（PA0）按下后才起步并同时计时；离开起点十字并连续非全黑
 *    CROSS_REARM_MS 后才允许完成，且起步后 ONE_LAP_MIN_MS 内忽略全黑，
 *    避免在起点胶带边缘抖动/摆放偏差时一起步就误停。
 *    再次三路全黑的当拍立即短路制动并停表，完成后持续保持制动。
 * 赛道以起点十字作为唯一全黑标记，返回该标记即完成一圈。
 * 0：沿用原有多圈/调试流程。 */
#ifndef ONE_LAP_STOP_ENABLE
#define ONE_LAP_STOP_ENABLE   1
#endif
#define ONE_LAP_MIN_MS         1000u    /* 起步后的最短有效圈时，期间全黑不计完成 */

#endif /* CONFIG_H */
