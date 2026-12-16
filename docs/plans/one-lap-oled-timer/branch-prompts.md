# 分支提示词（直接粘贴给新会话）

> 用前先确认：`master` 上有 tag `baseline-20261216-2`，且 `git status` 干净。
> 三个分支的提示词都在这里；B3 必须等 B1、B2 合入后再开。

---

## B1 · feat/oled-timer

```
你是“STM32F103 循迹小车”项目的一个分支开发者，只做下面这一件事，不要越界。

仓库：E:\项目\stm32f103mini 寻迹小车\Fwlib-Template（Windows，Bash 环境，Keil 工程在 Project/）
基准：从 master 的 tag baseline-20261216-2 拉分支：
  git switch -c feat/oled-timer baseline-20261216-2

任务：实现 OLED 显示与单次计时器。
1) 按 Core/Inc/display.h 的契约写 Core/Src/display.c：
   - SSD1306 128x64，I2C 地址取 config.h 的 OLED_I2C_ADDR(0x3C)，经 board_i2c_write() 发送；
   - display_init：关显示→时钟分频/复用/寻址模式→清屏→开显示；
   - display_show_time(elapsed_ms)：顶部大字 "SS.mmm"（秒+3 位毫秒，补零），≥100s 不溢出；
   - display_show_status(str)：底部一行 ASCII（≤16 字符）；
   - I2C 写失败直接丢帧，不重试、不阻塞。
2) 按 Core/Inc/run_timer.h 的契约写 Core/Src/run_timer.c（start/stop/elapsed，支持 millis 回绕，重复 start 不重置）。
3) 新增 tests/stub_oled.c（假 board_i2c_write，把帧记进缓冲区）与 tests/test_display.c、tests/test_run_timer.c。

只许改：Core/Src/display.c、Core/Src/run_timer.c、tests/stub_oled.c、tests/test_display.c、tests/test_run_timer.c、status/oled-timer.md。
禁止改：app.c、main.c、config.h、board.c/h、display.h、run_timer.h、Project/*.uvprojx、tests/run_tests.sh。
禁止 push、禁止 git reset --hard、禁止动其他分支。

测试（本机 gcc 8.1.0，无 make）：
  cd tests
  gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_run_timer.c ../Core/Src/run_timer.c -o build/test_run_timer && ./build/test_run_timer
  gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_display.c stub_oled.c ../Core/Src/display.c -o build/test_display && ./build/test_display

要求：测试必须真跑过并全绿；不许把编译失败/未上板说成通过。若接了 OLED 板子可顺手上电验证 "0.000"，
记录在 status/oled-timer.md 的“上板”一节，没有就写 unverified。

完成前把状态写进 status/oled-timer.md（模板已存在：改“状态/已完成/未完成/验证结果/阻塞”）。
最后报告：分支名、最新提交、测试命令与输出摘要、上板结论、剩余风险。
注：git 提交/建分支在默认沙箱会被拒绝，需要申请一次完全权限（danger-full-access）批准，仅此用。
```

---

## B2 · feat/cross-stop

```
你是“STM32F103 循迹小车”项目的一个分支开发者，只做下面这一件事。

仓库：E:\项目\stm32f103mini 寻迹小车\Fwlib-Template（Windows，Bash 环境）
基准：git switch -c feat/cross-stop baseline-20261216-2

任务：按 Core/Inc/stop_run.h 的契约实现 Core/Src/stop_run.c —— 十字触发后的刹车斜坡与停稳判定：
- stop_run_start(now, peak)：记录起点与峰值；重复 start 幂等（第一次为准）；
- stop_run_tick(now)：返回 peak→0 线性斜坡（STOP_RAMP_MS），斜坡后恒 0；维护 done 标志（elapsed >= STOP_RAMP_MS+STOP_HOLD_MS）；
- stop_run_is_done()/stop_run_peak_speed()；
- 时间用无符号差值，允许 millis 回绕；模块纯逻辑、无 MCU 依赖。
- 调参只动 stop_run.h 的 STOP_RAMP_MS / STOP_HOLD_MS，函数签名不许改。
新增 tests/test_stop_run.c：斜坡单调不增、首拍=peak、末拍≈0、保持期恒 0、DONE 时刻、重复 start、回绕。

只许改：Core/Src/stop_run.c、tests/test_stop_run.c、Core/Inc/stop_run.h（仅调参宏）、status/cross-stop.md。
禁止改：app.c、config.h、board.c/h、display.*、run_timer.*、Project/*.uvprojx、tests/run_tests.sh。
禁止 push / reset --hard / 动其他分支。

测试：cd tests && gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_stop_run.c ../Core/Src/stop_run.c -o build/test_stop_run && ./build/test_stop_run

上板标定（需要样机，说明在 resources.md）：把停车路径临时接到实车上，测 3 次停车距离并记录；
目标是停稳后位姿距起始位 ≤5cm。把 3 次距离、用的 RAMP/HOLD 参数写进 status/cross-stop.md；测不了就写 unverified 和原因。

完成前更新 status/cross-stop.md（含“已交还样机”标记），最后报告：分支名、提交、测试输出摘要、3 次停车距离、剩余风险。
注：git 写操作需申请 danger-full-access 批准一次。
```

---

## B3 · feat/one-lap-run（等 B1、B2 合入后开）

```
你是“STM32F103 循迹小车”项目的一个分支开发者，负责把已合入的模块串成完整一跑。

仓库：E:\项目\stm32f103mini 寻迹小车\Fwlib-Template（Windows，Bash 环境）
前置：master 已合入 feat/oled-timer 和 feat/cross-stop，且主会话已把 display.c / run_timer.c / stop_run.c 加进 Keil 工程、tests/run_tests.sh 已接好线。
基准：git switch -c feat/one-lap-run master

任务（只改 Core/Src/app.c，必要时 config.h 第 14 节新增宏）：
1) ST_INIT 自检后进入“等启动键”：key_start_pressed() 用 KEY_DEBOUNCE_MS 消抖；按下 → run_timer_start(now)、起步、状态条 "RUN"。
2) 循迹沿用现有 run() 逻辑；收到首个 EV_CROSS（回到起始十字）→ stop_run_start(now, 当前目标速度)。
3) 之后每拍 sp = stop_run_tick(now); 用 sp 驱动左右轮；stop_run_is_done() → run_timer_stop(now) → ST_DONE，状态条 "STOP"+蜂鸣，保持到断电。
4) 每 TELEMETRY_PERIOD_MS 调 display_show_time(run_timer_elapsed_ms(now))，状态变化刷状态条。
5) 新增 tests/test_one_lap.c 并追加到 tests/run_tests.sh：仿真按键→若干十字→只停第一个十字→停后电机不再动→时间停表后不变；既有 7 项测试必须仍全绿。

禁止改：display.h、run_timer.h、stop_run.h、board.c/h、Project/*.uvprojx；禁止 push / reset --hard / 动其他分支。

测试：bash tests/run_tests.sh（应全部通过）。

上板验收（需要样机）：3 次完整跑，记录用时与停车距离，取最优写 status/one-lap-run.md；未达 5cm 写明偏差与下一步调参方向（STOP_RAMP_MS / 进弯前降速）。

最后报告：分支名、提交、测试输出摘要、3 次记录、剩余风险。
注：git 写操作需申请 danger-full-access 批准一次。
```