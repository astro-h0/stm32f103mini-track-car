#!/usr/bin/env bash
# PC 端逻辑测试（不依赖 make，本机 MinGW gcc 即可）
#
#   bash tests/run_tests.sh
#
# 与 tests/Makefile 等价；make 可用时两者任选其一。
# 新分支加测试时，在这里追加一行编译 + 一行运行即可。
set -u
cd "$(dirname "$0")" || exit 1

CC="${CC:-gcc}"
CFLAGS=(-std=c99 -Wall -Wextra -Werror -O1)
INC=(-I../Core/Inc)
SRC=../Core/Src
BUILD=build

mkdir -p "$BUILD"

fail=0
run_case() {
    local name="$1"; shift
    echo "== ${name} =="
    if ! "$@"; then
        echo "FAILED: ${name}"
        fail=1
    fi
}

# 1) 纯逻辑：lap_counter + line_follow
$CC "${CFLAGS[@]}" "${INC[@]}" test_logic.c "$SRC/lap_counter.c" "$SRC/line_follow.c" -o "$BUILD/test_logic" || exit 1
run_case "logic" ./"$BUILD/test_logic"

# 2) 完整状态机仿真（正式流程）
LOGIC=("$SRC/lap_counter.c" "$SRC/line_follow.c" "$SRC/motor.c" "$SRC/ir_sensor.c" "$SRC/telemetry.c" "$SRC/app.c")
PROD=(-DDEBUG_FULL_SPEED=0 -DONE_LAP_STOP_ENABLE=0)
$CC "${CFLAGS[@]}" "${PROD[@]}" "${INC[@]}" sim_main.c stub_board.c "${LOGIC[@]}" -o "$BUILD/sim" || exit 1
run_case "sim" ./"$BUILD/sim"

$CC "${CFLAGS[@]}" "${PROD[@]}" "${INC[@]}" test_lost_line.c stub_board.c "${LOGIC[@]}" -o "$BUILD/test_lost_line" || exit 1
run_case "lost_line" ./"$BUILD/test_lost_line"

$CC "${CFLAGS[@]}" "${PROD[@]}" "${INC[@]}" test_app_steering.c stub_board.c "${LOGIC[@]}" -o "$BUILD/test_app_steering" || exit 1
run_case "app steering" ./"$BUILD/test_app_steering"

# 3) 调试模式
$CC "${CFLAGS[@]}" -DONE_LAP_STOP_ENABLE=0 "${INC[@]}" test_debug_mode.c stub_board.c "${LOGIC[@]}" -o "$BUILD/test_debug_mode" || exit 1
run_case "debug mode" ./"$BUILD/test_debug_mode"

# 4) 简化循迹决策（直接 #include main.c）
STEER=(-DPC_TEST -DUNIT_NO_MAIN)
$CC "${CFLAGS[@]}" "${STEER[@]}" test_steer.c "$SRC/main.c" -o "$BUILD/test_steer" || exit 1
run_case "steer" ./"$BUILD/test_steer"

$CC "${CFLAGS[@]}" "${STEER[@]}" -DTRACK_CROSS=1 -DTRACK_LOSSLINE=1 test_steer.c "$SRC/main.c" -o "$BUILD/test_steer_alt" || exit 1
run_case "steer_alt" ./"$BUILD/test_steer_alt"

# 5) 单圈停车联调，链接真实电机、计时和 OLED 实现
ONE_LAP=(test_one_lap.c stub_board.c stub_oled.c "${LOGIC[@]}" "$SRC/run_timer.c" "$SRC/display.c")
$CC "${CFLAGS[@]}" "${INC[@]}" "${ONE_LAP[@]}" -o "$BUILD/test_one_lap" || exit 1
run_case "one lap" ./"$BUILD/test_one_lap"

$CC "${CFLAGS[@]}" -DDEBUG_FULL_SPEED=0 "${INC[@]}" "${ONE_LAP[@]}" -o "$BUILD/test_one_lap_formal" || exit 1
run_case "one lap formal" ./"$BUILD/test_one_lap_formal"

$CC "${CFLAGS[@]}" -DMOTOR_TRIM=60 "${INC[@]}" "${ONE_LAP[@]}" -o "$BUILD/test_one_lap_trim" || exit 1
run_case "one lap motor trim" ./"$BUILD/test_one_lap_trim"

$CC "${CFLAGS[@]}" "${INC[@]}" test_run_timer.c "$SRC/run_timer.c" -o "$BUILD/test_run_timer" || exit 1
run_case "run timer" ./"$BUILD/test_run_timer"

$CC "${CFLAGS[@]}" "${INC[@]}" test_display.c stub_oled.c "$SRC/display.c" -o "$BUILD/test_display" || exit 1
run_case "display" ./"$BUILD/test_display"

echo
if [ "$fail" -ne 0 ]; then
    echo "SOME TESTS FAILED"
    exit 1
fi
echo "ALL TESTS PASSED"
