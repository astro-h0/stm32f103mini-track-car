# status: feat/oled-timer（B1）

- 分支：`feat/oled-timer`
- 基准：`baseline-20261216-2`
- 状态：**完成**（含 K1 联调，待主会话合并）
- 已完成：
  - `Core/Src/display.c`：SSD1306 128x64 驱动（I2C1 PB6/PB7，400kHz，地址 0x3C）。初始化按“关显示 → 时钟分频/复用比/寻址模式/面板 → 清屏（RAM+屏）→ 开显示”；5x7 ASCII 字库（0x20..0x7E）；`display_show_time()` 顶部大字 `SS.mmm`（秒两位起步、毫秒三位补零，≥100s 自动降倍，最大 32 位毫秒也在 128 像素内）；`display_show_status()` 底部一行 ≤16 字符；时间区 y=0..47 与状态条 y=48..63 互不擦除。
  - 刷屏采用脏页/脏列窗口：只给与影子显存不同的页、且只发该页变化的最左..最右列；任何 `board_i2c_write()` 失败立即丢弃本帧（不重试、不延时、不续发）。
  - `Core/Src/run_timer.c`：单次计时器（start/stop/elapsed/is_running/reset），重复 start 不重置、停表冻结、未启动为 0、uint32 无符号差值支持 millis 回绕。
  - `tests/stub_oled.c`：假 `board_i2c_write`，按页/列命令重建 1KB 显存镜像并记录全部 I2C 帧，支持 `stub_oled_fail_at()` 注入失败。
  - `tests/test_display.c`：初始化序列、帧格式、时间布局与位权、≥100s 不溢出、状态条截断/保留时间区、脏窗口只发变化字节、I2C 失败丢帧与恢复。
  - `tests/test_run_timer.c`：启停/重复 start/停表冻结/重置/回绕。
  - **K1 联调（用户明确授权越界改 `Core/Src/app.c`）**：
    - 默认构建（`DEBUG_FULL_SPEED=1`，调试模式 = 纯循迹）：上电自检后**一直循迹、不掉头、不停车**；计时器**不自动开**，OLED 显示 `00.000` + `GO`；按下板载 **K1/PA0**（低有效、上拉、按下拉低）稳定 `KEY_DEBOUNCE_MS`(20ms) 后 `run_timer_start()` + `RUN`，时间开始每 100ms 更新；车不受影响继续循迹。短按/抖动按不起表，重复按不重开。
    - 正式构建（`DEBUG_FULL_SPEED=0`）：`ST_ARM` 里按 K1 立即起步并起表（“RUN”），未按则 `START_DELAY_MS`(5s) 兜底自动起步；跑完旧流程后 `ST_DONE` 停表显 “STOP”；`fault()` 停表显 “FAULT”。
    - `app_init()`：`display_init(); run_timer_reset(); display_show_time(0); display_show_status("READY")`。
    - `app_tick()`：每 `TELEMETRY_PERIOD_MS`(100ms) 刷 `display_show_time(run_timer_elapsed_ms(now))`。
    - GCC 主机构建下为 display/run_timer/key_start_pressed 提供**弱符号兜底**，只为让 `tests/run_tests.sh` 原链接清单继续通过；Keil（`__CC_ARM`/`__ARMCC_VERSION`）下不编译，固件工程漏加两个新 `.c` 会直接链接报错。
  - 临时联调自检（**未提交**，gitignore 的 `tests/build/`）：`k1_check.c`（正式流程 K1/短按/兜底）、`k1_debug.c`（默认流程：上电循迹但 0 计时 → 按 K1 起表 → 15s 循迹不掉头不停车）。
- 未完成：无（`Project/BH-F103.uvprojx` 已按用户授权登记 `Core/Src/display.c`、`Core/Src/run_timer.c`，XML 校验通过；Keil 编译需在你机器上执行，见风险 4）。
- 验证结果（本机 gcc 8.1.0，无 make；均在 `tests/` 下真实执行）：
  - `gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_run_timer.c ../Core/Src/run_timer.c -o build/test_run_timer && ./build/test_run_timer`
    → `test_run_timer: PASS (26 checks)`
  - `gcc -std=c99 -Wall -Wextra -Werror -O1 -I../Core/Inc test_display.c stub_oled.c ../Core/Src/display.c -o build/test_display && ./build/test_display`
    → `test_display: PASS (107 checks)`
  - `bash tests/run_tests.sh` → `ALL TESTS PASSED`（logic/sim/lost_line/app steering/debug mode/steer/steer_alt）。
  - 临时 harness：`K1 CHECK PASSED (elapsed 1005 ms)`、`DEBUG K1 CHECK PASSED (elapsed 14205 ms)`、`NO-KEY CHECK PASSED`。
  - `-fsanitize=address,undefined` 因 MinGW 8.1.0 缺 `-lasan/-lubsan` 未能运行（工具链缺库，非测试失败）。
- 上板：**unverified**（本机未接 OLED、未按实物 K1；显示布局用 stub 重放显存渲染 PNG 目视确认，K1/循迹逻辑用 PC 仿真确认）。
- 阻塞：无。
- 剩余风险：
  1. 驱动按常见 0.96" 模块（`A1` 列重映射 + `C8` COM 反扫）配置，实物方向相反需对调；
  2. 初始化整屏 1024B@400kHz 约 23ms，运行期只发脏窗口 1~3ms；100ms 刷一次；
  3. 字库只到 ASCII 0x7E，非可打印字符显示 `?`；
  4. 工程已登记两个新 `.c`（XML 校验通过），但本机没有 armcc，Keil 整机编译链接仍未实际执行，需在 Keil 里 Rebuild 确认；
  5. K1 真机电平/抖动未上板验证（PA0 上拉、按下拉低；软件消抖 20ms）；
  6. 默认构建里计时器起表点由 K1 决定，若实物 K1 接的不是 PA0 或按下为高电平，现象会是“按了不计时”；
  7. 正式流程的停表点（`ST_DONE`）是 b1 旧流程；B3 改一圈流程后需按 `stop_run_is_done()` 复核；K1 逻辑与 B3 重叠，合并以 B3 重写为准。
- 最近提交：本分支最新提交（见 `git log -1`）。