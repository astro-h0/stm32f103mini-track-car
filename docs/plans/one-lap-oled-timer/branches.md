# 分支拆分：题目二「1 圈寻迹 + OLED 计时 + 十字停车」

- 仓库：`E:\项目\stm32f103mini 寻迹小车\Fwlib-Template`
- 基准：`master` @ tag `baseline-20261216-2`（冻结时间 2026-12-16）
- 目标场景：小车放起始位（十字坐标位），按下启动键（KEY1/PA0）→ 同时开始计时 → 沿黑线循迹满 1 圈，回到起始十字 → 刹车停稳（位姿 ≤5cm）→ 计时自动停止 → OLED 显示最终用时并保持。
- 评分口径：速度 40s 内满分档；屏幕显示“布局与授课不同 + 含毫秒”目标 21~30 分；停车距离 ≤5cm 目标 5~10 分。

## 分支总表

| 序 | 分支 | 职责 | 只改这些路径 | 依赖 | 需要上板 |
|---|---|---|---|---|---|
| B1 | `feat/oled-timer` | SSD1306 驱动 + 单次计时器 | `Core/Src/display.c`、`Core/Src/run_timer.c`、`tests/test_display.c`、`tests/test_run_timer.c`、`tests/stub_oled.c` | 无 | 否（假 I2C 抓帧） |
| B2 | `feat/cross-stop` | 十字触发后的刹车斜坡与停稳判定 | `Core/Src/stop_run.c`、`tests/test_stop_run.c`、`Core/Inc/stop_run.h` 仅调参区 | 无 | 是（标定 5cm 停车） |
| B3 | `feat/one-lap-run` | 主流程联调：K1 启动 → 1 圈 → 十字停 → 停表 → 显示 | `Core/Src/app.c`、`tests/test_one_lap.c`、`tests/run_tests.sh`（只追加自己的 case）、`Core/Inc/config.h`（仅在需要新宏时） | B1、B2 合入并接线后 | 是（最终验收 3 次取最优） |

依赖图：

```
baseline-20261216-2
   ├── B1 feat/oled-timer ──┐
   └── B2 feat/cross-stop ──┤
                            └── 主会话合并 + 接线（uvprojx / run_tests.sh）
                                  └── B3 feat/one-lap-run
```

> B1 与 B2 可并行：B1 不需要样机，B2 需要样机标定，两者写不同文件、不碰同一行。
> B3 必须等 B1、B2 合入后再开，否则 app.c 里调用不到契约。

## B1 `feat/oled-timer` —— 显示与计时

**目标**
1. `display.c`：SSD1306 128x64（I2C，0x3C）初始化、清屏、时间显示、状态条。
   - 顶部大字：`SS.mmm`（秒 + 3 位毫秒），例如 `12.345`；≥100s 时显示 `100.000`（不溢出缓冲）。
   - 底部状态条：一行 ASCII，最多 16 字符（`READY` / `RUN` / `STOP`）。
2. `run_timer.c`：按 `run_timer.h` 契约实现 start/stop/elapsed，处理 `millis()` 回绕。

**禁止**：改 `app.c`、`main.c`、`config.h`、`board.*`、Keil 工程、`tests/run_tests.sh`。
**验收**：
- `tests/test_display.c`：用 `tests/stub_oled.c` 假冒 `board_i2c_write` 抓帧，断言：上电初始化序列（关显示/设地址/清屏/开显示）、`SS.mmm` 补零格式、时间 0 与 999999 边界、清屏帧。
- `tests/test_run_timer.c`：未启动=0、start 后走、stop 冻结、重复 start 不重置、回绕（`0xFFFFFF00 → 0x00000100`）。
- 编译命令：`gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_display.c stub_oled.c ../Core/Src/display.c -o build/test_display`（在 `tests/` 下执行）。
- 有样机时可选：接 OLED 到 PB6/PB7，上电显示 `0.000`（写进 status，没有就写 unverified）。

## B2 `feat/cross-stop` —— 十字停车

**目标**
按 `stop_run.h` 契约实现 `stop_run.c`：
- `start(now, peak)` 记录起点与峰值；重复 start 幂等（以第一次为准）。
- `tick(now)` 返回 `peak → 0` 的线性斜坡（时长 `STOP_RAMP_MS`），斜坡结束后为 0；同时维护 done 标志：`elapsed >= STOP_RAMP_MS + STOP_HOLD_MS` 后 `is_done()==1`。
- 时间用无符号差值，允许 `millis()` 回绕。

**调参区**：`STOP_RAMP_MS=120u`、`STOP_HOLD_MS=200u`（在 `stop_run.h`，本分支拥有；只允许改这两个宏和实现，不改函数签名）。

**禁止**：改 `app.c`、`config.h`、`board.*`、`display.*`、`run_timer.*`、Keil 工程、`run_tests.sh`。
**验收**：
- `tests/test_stop_run.c`：斜坡单调不增、首拍=peak、斜坡末拍≈0、保持期内恒 0、DONE 时刻正确、重复 start 不重置、回绕。
- 有样机时：把当前固件临时挂到停车路径（或真跑），测 3 次停车距离，把距离写进 `status/cross-stop.md`；目标 ≤5cm，未达标注 unverified 并记原因。

## B3 `feat/one-lap-run` —— 1 圈联调（收尾必做）

**目标**：只改 `app.c`（必要时 `config.h` 新宏），把三个模块串成完整一跑：
1. `ST_INIT` 自检后进入“等启动键”状态：`key_start_pressed()` 用 `KEY_DEBOUNCE_MS` 消抖；按下 → `run_timer_start(now)`、起步、状态条 `RUN`。
2. 循迹沿用现有 `run()` 逻辑；收到首个 `EV_CROSS`（回到起始十字）→ `stop_run_start(now, 当前目标速度)`。
3. 之后每拍 `uint16_t sp = stop_run_tick(now);` 用 `sp` 驱动左右轮；`stop_run_is_done()` → `run_timer_stop(now)` → `ST_DONE`，状态条 `STOP`，蜂鸣结束提示。
4. 主循环每 `TELEMETRY_PERIOD_MS` 调 `display_show_time(run_timer_elapsed_ms(now))`，状态变化时刷状态条。
5. `ST_DONE` 保持到断电（不重启、不再前进）。

**禁止**：改 `display.h`、`run_timer.h`、`stop_run.h`、`board.c/h`、Keil 工程。
**验收**：
- 新增 `tests/test_one_lap.c`：仿真“按键 → 走 N 个十字 → 停 → 时间冻结”，断言只停第一次十字、停后不再动、时间在停表后不变。
- 全部既有测试仍绿（`bash tests/run_tests.sh`）。
- 上板 3 次：记录每次用时与停车距离（卷尺/标尺），取最优填 `status/one-lap-run.md`；达不到 5cm 时写明偏差与下一步参数方向（改 `STOP_RAMP_MS` / 进弯前降速）。

## 交付物（每分支）

代码 + `status/<slug>.md`（模板见 `docs/plans/one-lap-oled-timer/status/`），完成后向主会话报告：分支名、最新提交、测试命令与输出摘要、上板结论（或 unverified）、剩余风险。