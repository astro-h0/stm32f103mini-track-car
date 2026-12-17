# PC 端逻辑测试（不需要 ARM 工具链）
#
#   make          # 编译并运行全部测试
#   make clean

CC     ?= gcc
CFLAGS := -std=c99 -Wall -Wextra -Werror -O1
INC    := -I../Core/Inc

SRC_DIR := ../Core/Src
LOGIC   := $(SRC_DIR)/lap_counter.c $(SRC_DIR)/line_follow.c \
           $(SRC_DIR)/motor.c $(SRC_DIR)/ir_sensor.c $(SRC_DIR)/telemetry.c \
           $(SRC_DIR)/app.c

BUILD := build

# 下面三个测试验证的是“正式流程”（5s 延时、正向 2 圈、掉头、反向 2 圈、停车），
# 固件默认 DEBUG_FULL_SPEED=1（K1 起步全速循迹），所以测试时要显式关掉。
PROD_FLAGS := -DDEBUG_FULL_SPEED=0 -DONE_LAP_STOP_ENABLE=0

all: run

$(BUILD):
	@mkdir -p $(BUILD)

$(BUILD)/test_logic: test_logic.c $(SRC_DIR)/lap_counter.c $(SRC_DIR)/line_follow.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/sim: sim_main.c stub_board.c $(LOGIC) | $(BUILD)
	$(CC) $(CFLAGS) $(PROD_FLAGS) $(INC) $^ -o $@

$(BUILD)/test_lost_line: test_lost_line.c stub_board.c $(LOGIC) | $(BUILD)
	$(CC) $(CFLAGS) $(PROD_FLAGS) $(INC) $^ -o $@

$(BUILD)/test_app_steering: test_app_steering.c stub_board.c $(LOGIC) | $(BUILD)
	$(CC) $(CFLAGS) $(PROD_FLAGS) $(INC) $^ -o $@

# 调试模式：K1 起步、全速、十字直行不记圈、丢线不停车
$(BUILD)/test_debug_mode: test_debug_mode.c stub_board.c $(LOGIC) | $(BUILD)
	$(CC) $(CFLAGS) -DONE_LAP_STOP_ENABLE=0 $(INC) $^ -o $@

$(BUILD)/test_one_lap: test_one_lap.c stub_board.c stub_oled.c $(LOGIC) $(SRC_DIR)/run_timer.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/test_one_lap_formal: test_one_lap.c stub_board.c stub_oled.c $(LOGIC) $(SRC_DIR)/run_timer.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) -DDEBUG_FULL_SPEED=0 $(INC) $^ -o $@

$(BUILD)/test_one_lap_trim: test_one_lap.c stub_board.c stub_oled.c $(LOGIC) $(SRC_DIR)/run_timer.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) -DMOTOR_TRIM=60 $(INC) $^ -o $@

$(BUILD)/test_run_timer: test_run_timer.c $(SRC_DIR)/run_timer.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/test_display: test_display.c stub_oled.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

# 简化循迹程序的转向/十字/丢线决策（#include ../Core/Src/main.c）
STEER_FLAGS := -DPC_TEST -DUNIT_NO_MAIN

$(BUILD)/test_steer: test_steer.c ../Core/Src/main.c | $(BUILD)
	$(CC) $(CFLAGS) $(STEER_FLAGS) $< -o $@

$(BUILD)/test_steer_alt: test_steer.c ../Core/Src/main.c | $(BUILD)
	$(CC) $(CFLAGS) $(STEER_FLAGS) -DTRACK_CROSS=1 -DTRACK_LOSSLINE=1 $< -o $@

run: $(BUILD)/test_logic $(BUILD)/sim $(BUILD)/test_lost_line $(BUILD)/test_app_steering \
     $(BUILD)/test_debug_mode $(BUILD)/test_steer $(BUILD)/test_steer_alt \
     $(BUILD)/test_one_lap $(BUILD)/test_one_lap_formal $(BUILD)/test_one_lap_trim \
     $(BUILD)/test_run_timer $(BUILD)/test_display
	@echo "== logic =="
	@./$(BUILD)/test_logic
	@echo "== sim =="
	@./$(BUILD)/sim
	@echo "== lost_line =="
	@./$(BUILD)/test_lost_line
	@echo "== app steering =="
	@./$(BUILD)/test_app_steering
	@echo "== debug mode (K1 + full speed) =="
	@./$(BUILD)/test_debug_mode
	@echo "== steer (cross=straight, lost=stop) =="
	@./$(BUILD)/test_steer
	@echo "== steer (cross=left, lost=search) =="
	@./$(BUILD)/test_steer_alt
	@./$(BUILD)/test_one_lap
	@./$(BUILD)/test_one_lap_formal
	@./$(BUILD)/test_one_lap_trim
	@./$(BUILD)/test_run_timer
	@./$(BUILD)/test_display

clean:
	rm -rf $(BUILD)

.PHONY: all run clean
