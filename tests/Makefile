# PC 端逻辑测试（不需要 ARM 工具链）
#
#   make          # 编译并运行全部测试
#   make clean

CC     ?= gcc
CFLAGS := -std=c99 -Wall -Wextra -Werror -O1
INC    := -I../Core/Inc

SRC_DIR := ../Core/Src
LOGIC   := $(SRC_DIR)/motor.c $(SRC_DIR)/ir_sensor.c $(SRC_DIR)/telemetry.c \
           $(SRC_DIR)/app.c

BUILD := build

all: run

$(BUILD):
	@mkdir -p $(BUILD)

$(BUILD)/test_one_lap: test_one_lap.c stub_board.c stub_oled.c $(LOGIC) $(SRC_DIR)/run_timer.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/test_one_lap_trim: test_one_lap.c stub_board.c stub_oled.c $(LOGIC) $(SRC_DIR)/run_timer.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) -DMOTOR_TRIM=60 $(INC) $^ -o $@

$(BUILD)/test_debug_mode: test_debug_mode.c stub_board.c $(LOGIC) | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/test_run_timer: test_run_timer.c $(SRC_DIR)/run_timer.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

$(BUILD)/test_display: test_display.c stub_oled.c $(SRC_DIR)/display.c | $(BUILD)
	$(CC) $(CFLAGS) $(INC) $^ -o $@

run: $(BUILD)/test_one_lap $(BUILD)/test_one_lap_trim $(BUILD)/test_debug_mode \
     $(BUILD)/test_run_timer $(BUILD)/test_display
	@echo "== one lap =="
	@./$(BUILD)/test_one_lap
	@echo "== one lap motor trim =="
	@./$(BUILD)/test_one_lap_trim
	@echo "== steering / start / stop =="
	@./$(BUILD)/test_debug_mode
	@echo "== run timer =="
	@./$(BUILD)/test_run_timer
	@echo "== display =="
	@./$(BUILD)/test_display

clean:
	rm -rf $(BUILD)

.PHONY: all run clean