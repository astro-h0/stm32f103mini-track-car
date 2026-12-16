# status: feat/oled-timer（B1）

- 分支：`feat/oled-timer`
- 基准：`baseline-20261216-2`
- 状态：**完成**（含 K1 联调，待主会话合并）
- 已完成：
  - `Core/Src/display.c`：SSD1306 128x64 驱动。初始化按“关显示 → 时钟分频/复用比/寻址模式/面板 → 清屏（RAM+屏）→ 开显示”执行；内置 5x7 ASCII 点阵（0x20..0x7E）；`display_show_time()` 顶部大字 `SS.mmm`（秒两位起步、毫秒三位补零，≥100s 自动降倍，最大 32 位毫秒也在 128 像素内）；`display_show_status()` 底部一行 ≤16 字符 ASCII；时间区 y=0..47 与状态条 y=48..63 互不擦除。
  - 刷屏采用脏页/脏列窗口：只给与影子显存不同的页、且只发该页变化的最左..最右列；任何 `board_i2c_write()` 失败立即丢弃本帧（不重试、不延时、不续发）。
  - `Core/Src/run_timer.c`：单次计时器（start/stop/elapsed/is_running/reset），重复 start 不重置、停表冻结、未启动为 0、uint32 无符号差值支持 millis 回绕。
  - `tests/stub_oled.c`：假 `board_i2c_write`，按页/列命令重建 1KB 显存镜像并记录全部 I2C 帧，支持 `stub_oled_fail_at()` 注入失败。
  - `tests/test_display.c`：初始化序列、帧格式、时间布局与位权、≥100s 不溢出、状态条截断/保留时间区、脏窗口只发变化字节、I2C 失败丢帧与恢复。
  - `tests/test_run_timer.c`：启停/重复 start/停表冻结/重置/回绕。
  - **K1 联调（用户明确授权越界改 `Core/Src/app.c`，仅本分支联调用）**：`app_init()` 末尾 `display_init(); run_timer_reset(); display_show_time(0); display_show_status("READY")`；`ST_ARM` 等板载 K1（PA0，`key_start_pressed()`）消抖 `KEY_DEBOUNCE_MS` 后 `run_timer_start()` + “RUN” + 起步，未按键仍保留 `START_DELAY_MS` 兜底自动起步（既有测试时序不变）；`app_tick()` 每 `TELEMETRY_PERIOD_MS`(100ms) 刷 `display_show_time(run_timer_elapsed_ms(now))`；`ST_DONE` 首拍 `run_timer_stop()` + “STOP”；`fault()` 停表并显示 “FAULT”；调试模式起跑同样启动计时。
  - `app.c` 在 GCC 主机构建下为 display/run_timer/key_start_pressed 提供**弱符号兜底**，只为让 `tests/run_tests.sh` 现有链接清单（不含 display.c/run_timer.c）继续通过；Keil（`__CC_ARM`/`__ARMCC_VERSION`）下该段不编译，因此固件工程若漏加两个新 `.c` 会直接链接报错，不会静默黑屏。
  - 临时联调自检（**未提交**，在 gitignore 的 `tests/build/`）：`k1_check.c` 用强符号模拟 K1 与屏幕，验证“短按不起步 / 按住约 20ms 起步并开始计时 / 显示值最多落后一个刷屏周期”；`-DNO_KEY` 变体验证 5s 兜底起步。
- 未完成：`Project/*.uvprojx` 按分工禁改，合并时由主会话把 `display.c`、`run_timer.c` 加进 Keil 工程（**必须加，否则 Keil 链接失败**）。
- 验证结果（本机 gcc 8.1.0，无 make；均在 `tests/` 下真实执行）：
  - `gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_run_timer.c ../Core/Src/run_timer.c -o build/test_run_timer && ./build/test_run_timer`
    → `test_run_timer: PASS (26 checks)`
  - `gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_display.c stub_oled.c ../Core/Src/display.c -o build/test_display && ./build/test_display`
    → `test_display: PASS (107 checks)`
  - `bash tests/run_tests.sh`（改了 app.c 之后复跑）→ `ALL TESTS PASSED`（logic/sim/lost_line/app steering/debug mode/steer/steer_alt 全绿）。
  - K1 联调自检（临时 harness，见上）→ `K1 CHECK PASSED (elapsed 1005 ms)`、`NO-KEY CHECK PASSED`。
  - 说明：`-fsanitize=address,undefined` 在本机 MinGW 8.1.0 缺 `-lasan/-lubsan`，未能运行（非测试失败，是工具链缺库）。
- 上板：**unverified**（本机未接 OLED/未按实物 K1；显示布局用 stub 重放显存渲染 PNG 目视确认，K1 逻辑用 PC 仿真确认）。
- 阻塞：无。
- 剩余风险：
  1. 驱动按常见 0.96" 模块（`A1` 列重映射 + `C8` COM 反扫）配置，若实物方向相反需调这两个命令；
  2. 400kHz 下初始化整屏 1024B 约 23ms，运行期只发脏窗口通常 1~3ms；主循环每 100ms 刷一次；
  3. 字库只到 ASCII 0x7E，非可打印字符显示为 `?`；
  4. 未在 Keil/硬件上编译链接，需合并后补一次整机编译；
  5. K1 真机时序（`key_start_pressed()` 无硬件消抖 + PA0 上拉/下拉实际电平、抖动）未上板验证，只做了软件消抖与 PC 仿真；
  6. 计时在 `ST_DONE` 停表（b1 旧流程 = 斜坡停车结束）；B3 改成一圈流程后应按 `stop_run_is_done()` 停表，届时需复核停表点；
  7. `app.c` 的 K1 改动与 B3 的 `feat/one-lap-run` 重叠，合并时以 B3 状态机重写为准，避免重复实现。
- 最近提交：本分支最新提交 `feat(oled-timer): K1(PA0) 按下即启动计时并在 OLED 显示`（见 `git log -1`）。