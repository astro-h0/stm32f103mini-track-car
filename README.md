# 寻迹小车固件（STM32F103RCT6 / 野火 MINI 板）

配套文档：`../../docs/01_wiring_and_architecture.md`（接线与框架，v1.0）。

## 1. 目录

```
Fwlib-Template/
  Core/
    Inc/
      config.h       所有可调参数（流程、速度、PD、时间、阈值）
      board.h        板级抽象接口（纯 C，不含 MCU 头）
      motor.h        L298N 电机接口
      ir_sensor.h    三路红外接口
      line_follow.h  PD 接口
      lap_counter.h  十字事件检测
      telemetry.h    串口遥测接口
      app.h          业务状态机
    Src/
      board.c        寄存器级 BSP：GPIO / TIM3 PWM / ADC1 / USART1 / SysTick / 蜂鸣器
      motor.c        -1000..+1000 -> 方向 + PWM
      ir_sensor.c    电平归一化 + 误差
      line_follow.c  Q8 定点 PD
      lap_counter.c  全黑去抖 + 重新武装
      telemetry.c    串口遥测（100ms 上报一行）
      app.c          5s 延时（蜂鸣）、计圈、掉头、斜坡停车、完成提示、故障
      selftest.c     电机/红外自检（排障用，SELF_TEST_MODE）
      main.c         入口（默认=简化调试循环；USE_FULL_APP=1 切回完整流程）
  Project/           Keil 工程（BH-F103.uvprojx / uvoptx）
  User/              模板中断文件 stm32f10x_it.c + 空壳 main.c
  Libraries/         CMSIS + StdPeriph 3.5.0（模板原带）
  tests/             PC 端测试（不需要 ARM 工具链）
  README.md
```

分三层，**逻辑层不包含任何 MCU 头文件**，所以能在 PC 上编译并跑完整状态机仿真。

## 2. Keil 工程（已生成）

直接打开 `Project/BH-F103.uvprojx`。本工程就是你的 `11-新建工程—固件库版本/Fwlib-Template` **原位改造**的版本；改造前已整目录备份为 `Fwlib-Template_原始备份`（同在 `11-新建工程—固件库版本/` 下）。芯片是 **STM32F103RCT6**（256K Flash / 48K RAM，高密度），模板的器件与宏本来就是 RC/HD，所以改的地方比 RB 少：

| 项 | 模板原样 | 现在 |
|---|---|---|
| 器件 | STM32F103RC | 保持不变（RC / 高密度） |
| IROM / IRAM | 256K / 48K | 保持不变 |
| Flash 算法 | STM32F10x_512 / `-FL080000` | 保持不变（RCT6 是 256K 芯片，但按书 p49，界面/算法选 512 即可，Keil 仍按 256K 限制） |
| 宏 | STM32F10X_HD | 不变 |
| 启动文件 | startup_stm32f10x_hd.s | 不变 |
| C99 | 关 | 开（`uint64_t` 时间差需要） |
| Include | 无 Core | 增加 `..\Core\Inc` |
| 组 | USER 组带 main.c | 按模块拆成四组：BSP(`board.c`)、DRIVER(`motor.c` `ir_sensor.c`)、CONTROL(`line_follow.c` `lap_counter.c`)、APP(`telemetry.c` `app.c` `main.c`)，路径 `..\Core\Src\`；USER 的 main.c 改为空壳注释 |

说明：
- 模板里 StdPeriph 的 .c 没有编入（`board.c` 是纯寄存器实现，只用库的头文件）；要多用库函数时再把 `Libraries/.../src` 加进工程。
- `stm32f10x_it.c` 的 `SysTick_Handler()` 已用 `#if !BOARD_OWNS_SYSTICK` 包住，保持 `config.h` 里 `BOARD_OWNS_SYSTICK 1` 即可，不会重复定义。
- 已开 MicroLIB；`dbg_printf` 自带格式化，不依赖 `printf`/`vsnprintf`。
- 默认 HSE=8MHz（野火 MINI 板载晶振）。若晶振不是 8MHz，改 `stm32f10x.h` 的 `HSE_VALUE`，否则 72MHz、串口波特率、定时全错。
- 若手上是 RBT6（128K）而非 RCT6，把器件换 RB、算法换 128、启动文件换 md、宏换 `STM32F10X_MD` 即可，业务代码不用动。
- 工程文件已通过 XML 校验与全部源码的 gcc 语法编译（用真实 CMSIS/SPL 头文件，无警告）；启动文件汇编与链接需在 Keil 里确认。
- **野火 MINI 板载占用**：LED1=PC2、LED2=PC3、KEY1=PA0、KEY2=PC13、SPI-FLASH=PA4(CS)/PA5(CLK)/PA6(MISO)/PA7(MOSI)。所以蜂鸣器用 PC1（底板 J7 31-32 跳帽，与电位器 J7 1-2 互斥），电池检测不接；状态灯直接用板载 LED1=PC2，不用外接；PA6/PA7 做 PWM 时 **不要启用 SPI1**；PA4/PA5 不碰。

## 3. 引脚

| 功能 | 引脚 | 说明 |
|---|---|---|
| ENA / PWM_L（板上丝印“通道A使能”） | PA6 | TIM3_CH1 |
| ENB / PWM_R（板上丝印“通道B使能”） | PA7 | TIM3_CH2 |
| IN1 / IN2 | PB0 / PB1 | 左电机方向 |
| IN3 / IN4 | PB10 / PB11 | 右电机方向 |
| 红外 L / C / R | PA1 / PA2 / PA3 | 上拉输入，模块用 3.3V 供电 |
| 蜂鸣器 | PC1 | 底板 J7 31-32 跳帽；低电平响；与电位器 J7 1-2 互斥（电池检测不接） |
| 调试串口 | PA9 / PA10 | USART1 115200 8N1 |
| LED | PC2 | 板载 LED1，低电平亮；LED2(PC3) 未用 |

## 4. 模块划分（每个模块一个 .c/.h）

| 模块 | 文件 | 职责 | 对外接口 |
|---|---|---|---|
| BSP | `board.c/.h` | GPIO/TIM3 PWM/ADC1/USART1/SysTick/按键/LED/蜂鸣器，唯一直接写寄存器的文件 | `board_init` `millis` `led_set` `beep_set` `key_pressed` `battery_mv` `dbg_printf` 等 |
| 电机 | `motor.c/.h` | `-1000..+1000` → IN1~IN4 方向 + ENA/ENB PWM；制动/滑行 | `motor_init` `motor_set` `motor_brake` `motor_coast` |
| 红外 | `ir_sensor.c/.h` | 三路归一化、掩码、误差、十字位图 | `ir_init` `ir_mask` `ir_cross` `ir_error` |
| 循迹 | `line_follow.c/.h` | Q8 定点 PD，误差 → 转向量 | `lf_reset` `lf_step` |
| 计圈 | `lap_counter.c/.h` | 读到三路全黑立即计事件（无时间门槛）、离开全黑 150ms 重新武装 | `cross_init` `cross_disarm` `cross_update` |
| 遥测 | `telemetry.c/.h` | 100ms 上报一行，内部限频 | `telemetry_init` `telemetry_task` |
| 应用 | `app.c/.h` | 状态机与时序（要求 1/2/3 全在这里） | `app_init` `app_tick` `app_state` `app_fault_code` |
| 入口 | `main.c` | `board_init(); app_init(); for(;;) app_tick();` | — |

`main.c` 只有流程调用；`app.c` 只做时序编排；模块之间只通过头文件函数交互；`config.h` 放全部可调宏。

### 4.1 时间怎么读（不再满屏算时间）

控制节拍固定 5ms（`CONTROL_PERIOD_MS`），`app.c` 里所有计时都用节拍数：

```c
#define T(ms) ((uint32_t)(ms) / (uint32_t)CONTROL_PERIOD_MS)   /* 毫秒 -> 节拍 */
...
if (since(s_enter) >= T(START_DELAY_MS)) start_run_fwd();      /* 一眼看懂 */
```

- `s_tick` 每 5ms 加 1；`since(x)` = 从 x 到现在过了多少拍；
- 想调某个时长，只改 `config.h` 里的毫秒常量，例如 `START_DELAY_MS`、`TURN_MS`、`BRAKE_RAMP_MS`；
- 不再出现到处 `now - s_xxx >= 某毫秒数` 的写法。

### 4.2 改参数速查表

| 想改什么 | 改哪个宏（`config.h`） | 默认 | 作用 |
|---|---|---|---|
| **调试模式开关** | **`DEBUG_FULL_SPEED`** | **1** | **1=上电即循迹；0=正式流程** |
| 调试模式速度 | `SPEED_DEBUG` | 700 | 调试模式基础速度（700 = 70% 占空比） |
| 调试模式差速 | `SPEED_DEBUG_SLOW` / `SPEED_DEBUG_FAST` | 600 / 850 | 转弯时慢轮 / 快轮的死值（慢轮要高于电机启动死区） |
| 调试模式自动掉头 | `DEBUG_UTURN_ENABLE` | **0** | 0=纯循迹不掉头（master）；1=计满圈数掉头（turn-test 合并后） |
| 调试模式掉头时长 | `DEBUG_TURN_MS` | 800 | 原地旋转多少 ms（开环，靠实测调） |
| 按键消抖 | `KEY_HOLD_MS` | 20 | 当前流程不用按键，留作以后加回 K1 用 |
| 直行补偿 | `MOTOR_TRIM` | 0 | 右轮偏置，修“同占空比不同转速” |
| 起步倒计时 | `START_DELAY_MS` | 5000 | 要求1：蜂鸣 5s 后起步（`DEBUG_FULL_SPEED=0` 时有效） |
| 正/反向圈数 | `TARGET_FWD` / `TARGET_REV` | 2 / 2 | 要求3 |
| 巡航速度 | `SPEED_CRUISE` | 600 | 千分比，越大越快 |
| 末圈降速 | `SPEED_APPROACH` | 380 | 给 5cm 停车留刹车距离 |
| 掉头时间 | `TURN_MS` | 1500 | 开环掉头转角 |
| 停车斜坡 | `BRAKE_RAMP_MS` / `BRAKE_HOLD_MS` | 80 / 220 | 收油 + 抱死 |
| 跑圈超时 | `LAP_TIMEOUT_MS` | 45000 | 超过报故障 3 |
| 循迹灵敏度 | `LF_KP` / `LF_KD` | 1300 / 500 | Q8：/256 为等效增益 |
| 丢线保护 | `LOST_MS` / `LOST_FWD_MS` | 120 / 2000 | 短暂直行 / 报故障 2 |

### 4.3 调试模式：上电即循迹（当前默认）

`config.h` 的 `DEBUG_FULL_SPEED = 1` 时，程序不走“5s 延时 → 2 圈 → 掉头 → 2 圈 → 停车”，而是：

| 时机 | 现象 |
|---|---|
| 上电 | 进入自检（`INIT_MS`，默认 500ms）：**蜂鸣器常响**当上电提示音，电机不转 |
| 自检到点 | **不用按任何键**，自动起跑（`SPEED_DEBUG=700`，即 70% 占空比，没有软启动、没有斜坡），蜂鸣器停 |
| 左探头压黑（`m=0x01/0x03`） | 左转：左轮 `SPEED_DEBUG_SLOW`(600)、右轮 `SPEED_DEBUG_FAST`(850)（中间探头是黑是白都不管） |
| 右探头压黑（`m=0x04/0x06`） | 右转：左轮 850、右轮 600 |
| 居中 / 全白 / 左右同时黑（`m=0x02/0x00/0x05`） | 两轮同速直行 |
| 压到十字（三路全黑 `m=0x07`） | 直行通过 + **计一圈**：**读到全黑的那一拍立刻计**（`CROSS_BLACK_MS=0`，没有“黑够久”的时间门槛）；之后只要**不再是三路全黑**（压回车道线 m=2 就算离开）持续 `CROSS_REARM_MS`（150ms）就复位，下一圈照常计。串口 `f=` 就是圈数 |
| 计满 `DEBUG_UTURN_LAPS`（2）圈 | **master 上不掉头**：`DEBUG_UTURN_ENABLE=0`，圈数只写进串口 `f=`，车继续沿赛道跑。改成 1 才刹停 + 原地掉头（turn-test 分支已标定 2400ms≈216°），完成后进反向段 |
| 丢线（三路全白） | 继续直行找线，**不停车、不报故障** |
| 想停下来 | **只能断电**（按 K1 已不再有任何作用） |

转向规则只有一条：**谁的边压到黑线就往哪边打舵，其余全部直行**。左右同时压黑（`0x05`）时方向判断不出来，也走直行，避免来回甩。

如果以后想恢复“按键起步/按键停车”，在 `app.c` 的 `ST_INIT` 和 `ST_RUN_FWD` 里各加回一个 `key_scan()` 判断即可；`board.c` 的 `key_pressed()` 一直保留着，引脚在文件头 `KEY_GPIO` / `KEY_BIT`（默认 **PB5**，低有效内部上拉）。

调参：转弯不再用“直行 ± 差速”，而是两个死值 —— 慢轮 `SPEED_DEBUG_SLOW`（低于约 550 电机就转不动，等于单轮驱动、原地打滑）、快轮 `SPEED_DEBUG_FAST`（太高进弯冲出去）。慢轮还转不动就 +30~50；弯道切不过去就加大 FAST 或减小 SLOW；进弯甩尾就减小 FAST。想整体快慢只改 `SPEED_DEBUG`（直行速度）。

**master 的定位：只管循迹，不管掉头。** 掉头动作单独放在 `turn-test` 分支标定（已得到 2400ms≈216°、`TURN_PWM=700`），两边都稳定后再合并过来。master 上 `DEBUG_UTURN_ENABLE=0`，任何时候都不会自动掉头，所以也不会再出现“跑到一半突然歪一下”。

**圈数准不准怎么查**（只影响串口 `f=`，不影响行车）：

1. 过 A 处胶带时串口 `m` 有没有出现 `7`？从没到过 7 = 车身斜着过胶带、三路凑不齐同时黑，把胶带顺着行进方向贴宽到 3cm，或把三个探头间距缩到 8~12mm。
2. `f=` 涨得比实际圈数快，说明 `CROSS_BLACK_MS=0` 太敏感 —— 急弯上三路同时压到黑线十几毫秒也会计一圈。把它改到 **40**（毫秒）即可，真胶带的全黑约 50~80ms，照样计得上。

要回到正式流程，把 `DEBUG_FULL_SPEED` 改成 0，其余代码不用动。

## 5. 串口遥测

每 100ms 一行：

```
st=3 m=2 e=0 l=580 r=620 f=1 r=0 v=11980 c=0
```

`st` 状态号（0 INIT…7 FAULT）、`m` 三路掩码（bit0=L）、`e` 误差、`l/r` 左右 PWM、`f/r` 正反向已计圈数、`v` 电池 mV、`c` 故障码（0 正常，1 低压，2 丢线，3 超时）。标定时看 `m` 和 `e` 判断极性与阈值；`v` 仅在接了分压时有效（本车不接）。

`st=7` 表示已进 FAULT：看 `c` 判断原因；本车没接电池分压，`v` 读数无效属正常
（程序只在读数 3.0V~10.8V 之间才判低压，悬空/未接不会误报）。

**丢线策略**：三路全白（`m=0`）时不再立刻报故障，程序把误差按 0 处理、保持直行找线；
连续全白超过 `LOST_FWD_MS`（`config.h`，默认 2000ms）才报故障码 2。刚离开线
不足 `LOST_MS`（120ms）的短暂全白也按直行处理，避免赛道接缝/十字边缘被误杀。

## 6. 电机/红外自检程序（排障优先，正式跑车前先跑一遍）

打开 `Core/Inc/config.h` 顶部，把开关改成 1：

```c
#define SELF_TEST_MODE    1
```

Keil 重新编译（F7）→ 烧录 → 车轮架空后上电，程序不再跑循迹流程，直接进入自检，8 秒循环：

| 时间 | 动作 |
| --- | --- |
| 0~1s | 两轮滑行 |
| 1~2s | 左轮正转（右轮滑行） |
| 2~3s | 右轮正转（左轮滑行） |
| 3~4s | 两轮同转，车应**前进** |
| 4~5s | 两轮反转，车应**后退** |
| 5~6s | 两轮抱死 |
| 6~8s | 两轮滑行，这段时间把三路探头依次放到黑线上看串口 |

串口 115200 每 250ms 一行：

```
T=3.25s ph=B-FWD ir=110(raw 110) mask=6 bat=1240 v
```

判读：

- 某个轮子某一段不转：查该轮电机两根线（输出 A/B）、ENA/ENB 是否接对、方向脚 PB0/PB1/PB10/PB11；
- 两轮都转，但 3~4s 车往后退：把该电机两根线对调，或改 `MOTOR_L_SIGN`/`MOTOR_R_SIGN`；
- 把探头压黑线时 `raw` 应变化；若压黑线读 `raw=1`，说明极性和假设相反，把 `IR_ACTIVE_LOW` 改 0；
- `raw` 恒定不变：查模块 VCC（3.3V）、GND、DO 是否分别接到 PA1/PA2/PA3；
- 本车不接电池分压：`v` 读数无效，`BAT_ADC_DIV/BAT_LOW_MV` 保持默认，无需标定。

⚠️ 测完把 `SELF_TEST_MODE` 改回 `0` 再编译烧录，否则一上电车就原地正反转。

## 7. 标定顺序（务必按序）

1. **电机方向**：架空车轮，串口发/或临时改 `main` 调 `motor_set(300,300)`。两轮都向前 → 不用改；反了把 `MOTOR_L_SIGN` / `MOTOR_R_SIGN` 改 `-1`。
2. **红外极性**：把车压在黑线上，看 `m`。压线应为 `m=2`（或 1~7 内对应值）；若压线读 0，把 `IR_ACTIVE_LOW` 取反。
3. **PD**：先用 `SPEED_CRUISE=350` 慢速跑直道，调 `LF_KP` 到不摆头；再调 `LF_KD` 抑制过弯超调。`LF_KP` 每次 ±200 试。
4. **停车距离**：量实际停车后车头到十字中心距离。偏远就加大 `APPROACH_TRIGGER_PCT`（提前降速）或降低 `SPEED_APPROACH`；冲过就反向调。`BRAKE_RAMP_MS` 调大更柔和。
5. **掉头**：量转完后的朝向，按比例改 `TURN_MS`（例如转少了 20°，`TURN_MS` 加 20%）。地面摩擦不同，每次换场地都要复核。
6. **圈时**：跑一圈记串口时间，把 `LAP_GUESS_MS` 设成实际值，末圈降速点更准。

## 8. 上车前检查

- 12V 与 5V 不短路；L298N 的 5V 跳线只保留一种供法。
- 红外模块 3.3V 供电（PA1~PA3 非 5V 容忍）。
- 电池低于 10.8V 的保护：本车没接分压，此保护不生效（接分压才启用）。
- 先架空测试 PWM 与方向，再落地。
- 蜂鸣器（PC1，J7 31-32 跳帽）：上电进 5s 倒计时应连续响；跑到终点停稳后再响 5s 自动静音。

## 9. PC 端测试

```bash
cd tests
mkdir -p build
# 没有 make 时（Windows Git Bash / MSYS）：
gcc -std=c99 -Wall -Wextra -Werror -I../Core/Inc \
    test_logic.c ../Core/Src/lap_counter.c ../Core/Src/line_follow.c \
    -o build/test_logic && ./build/test_logic

# 固定流程仿真：正向 2 圈 -> 原地掉头 -> 逆时针 2 圈 -> 起点停
gcc -std=c99 -Wall -Wextra -Werror -I../Core/Inc \
    sim_main.c stub_board.c \
    ../Core/Src/lap_counter.c ../Core/Src/line_follow.c ../Core/Src/motor.c \
    ../Core/Src/ir_sensor.c ../Core/Src/telemetry.c ../Core/Src/app.c -lmingw32 \
    -o build/sim && ./build/sim
```

（注意不要带 `main.c`，它和 `sim_main.c` 的 `main()` 冲突。）

`sim_main.c` 用假时间、假传感器把整套状态机跑一遍（2 圈 → 掉头 → 2 圈 → 停车），用来回归流程时序；真机上的传感器噪声、打滑、地面差异它测不出来。

循迹决策（第 10 节那个简化程序）也有 PC 测试：`test_steer.c` 直接 `#include "../Core/Src/main.c"`（带 `-DPC_TEST -DUNIT_NO_MAIN`，驱动层被隔离，只测决策），覆盖 010 直行、110/011 回正、100/001 急转、111 十字、000 丢线六种状态：

```bash
cd tests
gcc -std=c99 -Wall -Wextra -Werror -I../Core/Inc -DPC_TEST -DUNIT_NO_MAIN \
    test_steer.c -o build/test_steer && ./build/test_steer

# 换一组十字/丢线策略再跑一遍（十字原地左转、丢线找线）
gcc -std=c99 -Wall -Wextra -Werror -I../Core/Inc -DPC_TEST -DUNIT_NO_MAIN \
    -DTRACK_CROSS=1 -DTRACK_LOSSLINE=1 test_steer.c -o build/test_steer_alt && ./build/test_steer_alt
```

用 `make` 时这两组已经包含在 `run` 目标里。

## 10. 简化调试程序（默认，main.c）

现在上电跑的是 `Core/Src/main.c` 里的简化版：**所有逻辑都在 main 循环里，只改一个文件顶部的宏**，不用管状态机。

行为：

1. 上电打印接线，然后做**四步接线自检**（每步 `POWER_TEST_MS`，默认 2000ms）：
   ① 两轮前进 → ② 只左轮前进 → ③ 只右轮前进 → ④ 两轮后退，
   串口逐条打印当前在查哪一路；
2. 进入循迹循环：读三路红外 → 算左右轮 → 写 PWM；
3. 串口每 300ms 打印一行 `l=0 c=1 r=0  m=2  L=650 R=650`（`m` 是三路位掩码，bit0=L bit1=C bit2=R，1=看到黑线，所以全黑是 7、全白是 0）；LED 亮 = 任意一路看到黑线。

| 状态 | m | 动作 | 左轮 / 右轮（默认参数） |
|---|---|---|---|
| 中 | 2（010） | 直行 | 650 / 650 |
| 左右黑、中白 | 5（101） | 直行（跨线间隙/居中态） | 650 / 650 |
| 左+中 / 中+右 | 6 / 3 | 小幅回正 | 约 390 / 910 与 910 / 390 |
| 只剩左 | 1（100） | 急左转 | `SLOW_MIN` / `SPEED_STRAIGHT` |
| 只剩右 | 4（001） | 急右转 | `SPEED_STRAIGHT` / `SLOW_MIN` |
| **三路全黑** | 7（111） | **十字** | 按 `TRACK_CROSS` |
| **三路全白** | 0（000） | **丢线** | 按 `TRACK_LOSSLINE` |

十字的具体处理（`TRACK_CROSS`）：

| 取值 | 含义 |
|---|---|
| `CROSS_STRAIGHT`（默认，0） | 直行冲过十字：两侧轮同速 650，中途仍做小幅纠偏，出了十字自动恢复循迹 |
| `CROSS_LEFT`（1） | 原地左转（左轮后退、右轮前进）转满 `CROSS_SPIN_MS`（默认 350ms，需标定），之后停在十字上不再打转；车开出十字、三路不再是全黑，就自动回到循迹 |
| `CROSS_RIGHT`（2） | 原地右转，同上 |
| `CROSS_STOP`（3） | 停车，直到三路不再是全黑 |

丢线的具体处理（`TRACK_LOSSLINE`）：

| 取值 | 含义 |
|---|---|
| 0（默认） | 立即停车（`L=0 R=0`），车压在线上手动放回即可恢复 |
| 1 | 先按最后方向直行找线，连续丢线超过 `LOST_STOP_MS`（1500ms）才停车 |

注意：**十字和丢线的优先级高于普通循迹**。也就是说只要出现 111 或 000，就按上面两张表处理，不看单侧探头；`010` 和 `101` 永远是直行，这是修好“能转弯不能直行”的关键——**居中时两轮必须同速**，只有真的有偏差（e≠0）才加差速。

如果串口上“黑线压在中间探头上”读到的是 `m=5`（而不是 `m=2`），说明红外极性配反了（`IR_ACTIVE_LOW`），左右两路给出的方向也会跟着反，必须把 `config.h` 的 `IR_ACTIVE_LOW` 改成 0；读到 `m=1`/`m=4` 则是三根 DO 的接线顺序接错了，检查 PA1/PA2/PA3。

顶部参数（都在 `main.c` 第 1、2 节）：

- `IR_BLACK_LEVEL`：看到黑线时 DO 电平（默认 0=低电平）；
- `SPEED_STRAIGHT`：直行速度（默认 650，太小时两轮推不动）；
- `STEER_DELTA`：有偏差时的基础差速（默认 200，越大转得越猛，越容易来回摆）；
- `STEER_FAST_DELTA`：差速上限（默认 380，即最快的一侧 650+380 截到 `SPEED_STRAIGHT`、慢的一侧 650-380 截到 `SLOW_MIN`）；
- `TRACK_KP` / `TRACK_KD`：PD 纠偏增益（默认 800 / 300，除以 256 后使用；`KD` 用来压住摆动）；
- `SLOW_MIN`：转弯时慢轮下限（默认 250，低于它慢轮可能堵转不走）；
- `TRACK_CROSS` / `CROSS_SPIN_MS`：三路全黑时的策略与原地转时长（见上表）；
- `TRACK_LOSSLINE` / `LOST_STOP_MS`：三路全白时的策略与找线超时（见上表）；
- `RESAMPLE_N` / `RESAMPLE_US`：每轮采样次数与间隔（默认 3 次、100us 一次，按“或”合并），用来滤掉黑白交界的毛刺，别把 111 误判成十字；
- `MOT_TRIM_R`：直行跑偏微调（往右偏填负值，往左偏填正值）；
- `MOT_L_SIGN` / `MOT_R_SIGN`：某轮“前进”变后退就改成 -1；
- `POWER_TEST_MS` / `POWER_TEST_SPEED`：自检时长/速度（设 0 关闭）。

**电机不动排查顺序**（自检哪一步不动，就查那一路）：

1. L298N 12V 端子有没有电（电池电压）；
2. ENA/ENB 两根线是否接好（在 6 针排针最两端，丝印“通道A使能/通道B使能”，接 PA6/PA7；这里**没有跳帽**，悬空 = 不使能、轮子不转）；
3. L298N 的 GND 和板子 GND 连在一起没有；
4. 电机接在 OUT1/OUT2（输出A）、OUT3/OUT4（输出B）——**同一个电机的两根线必须在同一组两个端子上**，不能跨组；螺丝拧紧，线头不碰壳；
5. 串口（PA9→RX、PA10→TX，115200）能看到 `接线自检` 说明程序在跑；
6. 万用表量 L298N 排针：两轮前进时 ENA/ENB 对 GND 直流档约 1.6V（50% 占空比的平均值），IN1/IN2/IN3/IN4 有高低电平；量不到就查杜邦线是否真接到 PA6/PA7、PB0/PB1、PB10/PB11。

恢复完整流程（5s 蜂鸣/计圈/掉头/5cm 停车）：`main.c` 顶部 `#define USE_FULL_APP 1`，重新编译。

## 11. 已知限制

- 掉头是**开环定时**：十字上没有可跟随的线，靠 `TURN_MS` 标定，地面变化会带来几度误差。
- PD 是固定参数，没有速度环/编码器；电池电压下降后实际车速会变，串口 `v` 可用于判断。
- 十字检测靠“三路全黑”，如果赛道有急弯导致三路同时压黑，会误计一圈（当前赛道只有起点一个十字，风险低）。
- 代码只在 PC 上做了逻辑编译与仿真，并在本机用 gcc 对全部源文件做了语法校验（真实 CMSIS/SPL 头文件）；**本机没有 Keil MDK，未在 ARM 编译器上构建、也未上真机**；首次上电先架空。