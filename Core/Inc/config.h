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

/* ===================== 0. 单圈计时循迹参数（当前使用） ============
 * 流程：上电自检 INIT_MS -> 等 K1(PA0) 按下 -> 循迹并开始计时 ->
 *       回到起点十字（三路全黑）立即停车并停表，OLED 显示用时。
 */
#define SPEED_DEBUG            900u    /* 直行速度（千分比：900=90% 占空比） */

/* 转弯时的两轮速度（只在 steer_debug 里用，直行不看这些）。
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

/* ===================== 2. 时间（ms） ===================== */
#define INIT_MS                500u    /* 上电自检：等电池采样稳定、外设就绪 */
#define CROSS_REARM_MS         150u    /* 离开起点全黑后连续非全黑的武装时长 */
#ifndef CONTROL_PERIOD_MS
#define CONTROL_PERIOD_MS      2u      /* 控制周期 2ms -> 500Hz，提高过弯纠偏及时性 */
#endif
#define TELEMETRY_PERIOD_MS    100u    /* 串口遥测周期：100ms 一行，够看曲线又不刷屏 */

/* ===================== 3. 停车（5cm 判据） ===================== */
/* 检测到起点十字当拍抱闸（短路制动），并保持 BRAKE_HOLD_MS。 */
#define BRAKE_HOLD_MS          220u    /* 短路制动保持时长 */

/* ===================== 4. 故障 / 电池 ===================== */
#define BAT_LOW_MV             10800u  /* 3S 锂电保护点：3.6V/cell * 3 = 10.8V */
#define BAT_ADC_DIV            6u      /* PC1 分压比：(100k+20k)/20k = 6 */
                                       /* 满电 12.6V -> ADC 2.1V，在 3.3V 量程内 */

/* ===================== 5. 电机 / PWM ===================== */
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

/* ===================== 14. 单圈起点停车 ===================== */
/* K1（PA0）按下并消抖后起步，同时启动计时；离开起点十字并连续非全黑
 * CROSS_REARM_MS 后才允许完成，起步后 ONE_LAP_MIN_MS 内忽略全黑，
 * 避免在起点胶带边缘抖动/摆放偏差时一起步就误停。
 * 再次三路全黑的当拍立即短路制动并停表，完成后持续保持制动。
 * 赛道以起点十字作为唯一全黑标记，返回该标记即完成一圈。 */
#define ONE_LAP_MIN_MS         1000u    /* 起步后的最短有效圈时，期间全黑不计完成 */

/* ===================== 15. 初级地图：下坡 + 十字计数（OLED 分支） ===================== */
/* 起步下坡：K1 按下同拍起表，两轮同速低速下坡，不放大方向修正；
 * 离开起点 T 标并连续非全黑 CROSS_REARM_MS 后切到普通循迹并武装十字检测。
 * 坡上发飘/冲过头 -> 调低；下坡中途停住 -> 调高。 */
#define DESCENT_PWM            550u

/* 十字确认：三路全黑连续保持 CROSS_DEBOUNCE_MS 才计一次十字，过滤单拍噪声。
 * 8ms = 4 个控制拍；太大会让车冲过路口，太小可能被噪声误触发。 */
#define CROSS_DEBOUNCE_MS      8u

/* 十字处直行通过：两轮同速直行 STRAIGHT_HOLD_MS，期间忽略左右探头差速，
 * 驶出黑色路口区域后再恢复普通循迹并重新武装十字检测。
 * 注：本分支左右转/上坡尚未实现，所有指令都先按直行占位；后续分支替换。 */
#define STRAIGHT_HOLD_MS       140u

/* ===================== 16. 初级地图：十字处 90° 左右转弯 ===================== */
/* 原地差速转 90°：内轮反转、外轮正转，持续 TURN90_MS。
 * 标定方法：
 *   转不够 90°（转完中线在车左侧/找不到线）-> 每次 +20~30ms；
 *   转过头（转完线跑到车右侧、回正才找到）-> 每次 -20~30ms；
 *   原地转不动/打滑 -> 同时提高 OUTER 与 INNER 的绝对值。 */
#define TURN90_MS              500u
#define TURN90_OUTER_PWM       800     /* 转弯外轮（正转） */
#define TURN90_INNER_PWM       (-700)  /* 转弯内轮（负值 = 反转） */

/* 转完后的慢速找线：中间探头压黑即认为找到新方向的中线；
 * 线偏到对侧探头说明转过了，慢速反向回正；
 * 若在 TURN90_MS 之后又持续 TURN_FIND_TIMEOUT_MS 还没找到线，报故障 2。 */
#define TURN_FIND_PWM          550u    /* 找线外轮（慢速） */
#define TURN_FIND_INNER_PWM    (-550)  /* 找线内轮（负值 = 反转） */
#define TURN_FIND_TIMEOUT_MS   800u

/* p5 从复杂慢速段出来：确认黑十字后先按 SPEED_COMPLEX 直行一小段，
 * 让车身中心走到路口中心，再执行和 p3/p4 相同的左转 90°；
 * 只影响 p5，不改 p3/p4。 */
#define P5_PRE_LEFT_MS         200u

/* 本车左右整体镜像：实车实测，循迹里“左黑→左轮反转、右轮正转”这条指令能让车顺着
 * 线跑（闭环自洽），但同样的轮子方向做开环动作时车体实际向右原地转（传感器左右与
 * 电机左右同时和代码约定相反）。原地 90° 转弯是开环动作，必须按物理方向取反：
 *   1 = 原地转向输出/找线探头按物理方向取反（当前实车，现场 p3 实测为右转后设 1）；
 *   0 = 标准接线（不再镜像）。
 * 只影响原地转弯与转弯找线修正，不改变普通循迹的任何行为。 */
#ifndef TURN_MIRROR
#define TURN_MIRROR            1
#endif

/* ===================== 17. 初级地图：上坡定时直行并停车 ===================== */
/* p11 查表得到 ROUTE_CLIMB 后进入 ST_CLIMB，此后不再使用循迹探头：
 *   不弱修正、不识别 T 标/左侧黑线，两轮同速 CLIMB_PWM 直线冲坡；
 *   从确认 p11 起持续 CLIMB_RUN_MS 后，当拍停表、两轮短路抱闸进入 ST_STOP。
 * 标定：没到坡顶就停 -> 加大 CLIMB_RUN_MS（每次 +100~200ms）或检查电量；
 *       冲过坡顶/停不稳 -> 减小 CLIMB_RUN_MS（每次 -100~200ms）或调低 CLIMB_PWM。 */
#define CLIMB_RUN_MS           1000u   /* 确认 p11 后直线冲坡时长（ms） */
#define CLIMB_PWM              1000u   /* 上坡直行速度（千分比，1000=满占空比） */

/* 坡道驻车：停稳后（ST_DONE）两轮继续保持小 PWM 向上顶，防止短路抱闸在斜坡上缓慢后溜。
 * 0 = 纯短路抱闸（默认，先实车看抱闸够不够）；若停车后仍缓慢后溜，改成 250~350 实车标定，
 * 以“能稳稳停住且不向前蠕动”为准。 */
#ifndef CLIMB_HOLD_PWM
#define CLIMB_HOLD_PWM         0
#endif

/* 复杂段调试：三路全黑时立即抱闸停在原地并显示 ALLBLK，方便现场观察；
 * 1 = 停住锁存（仅调试观察，会拦截 p5 十字确认）；
 * 0 = 恢复正常 p5 十字检测并左转（完整路线运行必须为 0）。 */
#ifndef B2_DEBUG_STOP_ON_BLACK
#define B2_DEBUG_STOP_ON_BLACK 0
#endif

/* 复杂段屏蔽第一次三路全黑：第一次全黑当作误检忽略，不计十字、不刹车，
 * 并在接下来的 B2_ALLBLACK_IGNORE_MS 内冻结探头状态为全黑前的上一帧，
 * 始终沿用该状态继续转向（例如原本左转就一直左转）；
 * 窗口结束或之后再出现三路全黑才进入正常/调试处理。 */
#ifndef B2_IGNORE_FIRST_ALLBLACK
#define B2_IGNORE_FIRST_ALLBLACK 1
#endif
#ifndef B2_ALLBLACK_IGNORE_MS
#define B2_ALLBLACK_IGNORE_MS   300u /* 第一次三路全黑屏蔽时长（ms） */
#endif
#ifndef B2_ALLBLACK_STRAIGHT_MS
#define B2_ALLBLACK_STRAIGHT_MS 500u /* 第一次屏蔽结束后强制直行时长（ms） */
#endif
#ifndef B2_SECOND_ALLBLACK_STRAIGHT_MS
#define B2_SECOND_ALLBLACK_STRAIGHT_MS 1000u /* 第二次识别到三路全黑时强制直行时长（ms） */
#endif

/* 直接通电测试复杂曲线慢速段：
 * 1 = INIT 自检结束后不等待 K1、不走下坡/普通循迹，直接进入 ST_TRACK_SLOW；
 * 已视为经过 p4（十字序号=4），复杂段尽头遇到下一个黑十字仍按 p5(LEFT) 执行。
 * 0 = 保持原来的 K1 启动、下坡、路线完整流程。 */
#ifndef B2_DIRECT_START_SLOW
#define B2_DIRECT_START_SLOW   0
#endif

/* ===================== 18. 复杂地图：p4 后复杂曲线慢速闭环循迹 ===================== */
/* p4 指令 ROUTE_LEFT_SLOW：左转找线后进入 ST_TRACK_SLOW，用三路红外闭环循迹
 * （与普通循迹同一套规则：哪侧压黑往哪侧修正，全白按居中直行），直到 p5 黑十字
 * 触发路线表指令，出复杂段后恢复普通循迹速度。
 * 标定：弯道冲出/转不过来 -> 适当调低 SPEED_COMPLEX 或加大差速；
 *       弯道中间停住 -> 调高 SPEED_COMPLEX。 */
#define SPEED_COMPLEX           680u   /* 复杂曲线段缓慢直行速度（千分比） */
#define SPEED_COMPLEX_SLOW      420    /* 保留参数：当前两路压黑改为原地转，不再使用 */
#define SPEED_COMPLEX_FAST      700u   /* 保留参数：当前两路压黑改为原地转，不再使用 */
#define SPEED_COMPLEX_PIVOT_OUT 700u   /* 左中/中右压黑原地慢转：外轮正转（高于电机启动死区） */
#define SPEED_COMPLEX_PIVOT_IN  (-700) /* 原地慢转内轮反转，低速等到只剩中间压黑 */
#define SPEED_COMPLEX_HARD_SLOW (-700) /* 仅外侧一路压黑：同样慢速原地内轮反转 */
#define SPEED_COMPLEX_HARD_FAST 700u   /* 仅外侧一路压黑：同样慢速外轮 */

#endif /* CONFIG_H */
