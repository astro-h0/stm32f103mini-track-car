# 公共接口契约（冻结于 baseline-20261216-2）

以下头文件/签名在分支开发期间**只读**：分支只实现，不改签名、不改语义。
若发现契约缺陷，写进自己的 `status/<slug>.md`“阻塞”一节并报告主会话，由主会话统一改并重冻基线。

## 1. `Core/Inc/display.h`（B1 实现 `Core/Src/display.c`）

```c
void display_init(void);
void display_clear(void);
void display_show_time(uint32_t elapsed_ms);      /* 顶部大字 SS.mmm */
void display_show_status(const char *status);     /* 底部一行，≤16 字符 ASCII */
```

- 依赖：`board.h` 的 `board_i2c_write(0x3C, buf, len)`；写失败丢帧、不阻塞控制环。
- 地址/速率：`config.h` 的 `OLED_I2C_ADDR=0x3C`、`OLED_I2C_HZ=400000`（B1 不得改）。
- 布局：128x64；时间大字放 y=0 区域，状态条放最底部一行。

## 2. `Core/Inc/run_timer.h`（B1 实现 `Core/Src/run_timer.c`）

```c
void     run_timer_reset(void);
void     run_timer_start(uint32_t now_ms);        /* 重复 start 不重置 */
void     run_timer_stop(uint32_t now_ms);         /* 未运行时无副作用 */
uint8_t  run_timer_is_running(void);
uint32_t run_timer_elapsed_ms(uint32_t now_ms);   /* 未启动=0，停表后冻结，支持回绕 */
```

## 3. `Core/Inc/stop_run.h`（B2 实现 `Core/Src/stop_run.c`）

```c
void     stop_run_reset(void);
void     stop_run_start(uint32_t now_ms, uint16_t peak_permille);  /* 重复 start 幂等 */
uint16_t stop_run_tick(uint32_t now_ms);          /* 返回 0..peak 千分比；未触发=0 */
uint8_t  stop_run_is_done(void);                  /* elapsed >= RAMP+HOLD */
uint16_t stop_run_peak_speed(void);
```

调参宏：`STOP_RAMP_MS=120u`、`STOP_HOLD_MS=200u`（`#ifndef` 保护，B2 拥有调参区）。

## 4. `Core/Inc/board.h` 中 B2 起才新增的可用接口（已在基线实现，分支只调用）

```c
int      key_start_pressed(void);                      /* 板载 KEY1 = PA0，低有效 */
void     board_i2c_init(void);                         /* board_init() 已自动调用 */
int      board_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len); /* 0 成功，-1 超时/NACK */
```

现有接口（沿用，不改）：`board_init`、`board_tick_1ms`、`millis`、`led_set`、`beep_set`、`battery_mv`、`bsp_motor_pwm`、`bsp_motor_dir`、`bsp_ir_read`、`dbg_printf`、`key_pressed`。

## 5. app.c 接线时序（B3 负责实现）

```
上电:  board_init(); app_init(); stop_run_reset(); run_timer_reset(); display_init();
等待:  key_start_pressed() 消抖(20ms)按下
按下:  run_timer_start(now); 起步; 状态条 "RUN"
循迹:  每 5ms 控制拍; 收到 EV_CROSS:
         stop_run_start(now, s_target_speed);      // s_target_speed 为当前目标车速(千分比)
每拍:  sp = stop_run_tick(now); out_pwm(sp, sp);
停稳:  stop_run_is_done() -> run_timer_stop(now); 状态条 "STOP"; ST_DONE
显示:  每 TELEMETRY_PERIOD_MS: display_show_time(run_timer_elapsed_ms(now));
```

约定：
- 速度一律千分比（1000=满速），由 `out_pwm()` 转成 `bsp_motor_pwm` 的 0..7199。
- 任何模块不得在 5ms 控制拍里阻塞等待 I2C/串口（board_i2c_write 自身有超时，最坏返回 -1）。
- `ST_DONE` 之后不再改电机占空比、不再重开计时。