#!/usr/bin/env bash
# PC 端逻辑测试（不依赖 make，本机 MinGW gcc 即可）
#
#   bash tests/run_tests.sh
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

LOGIC=("$SRC/motor.c" "$SRC/ir_sensor.c" "$SRC/telemetry.c" "$SRC/app.c")
ONE_LAP=(test_one_lap.c stub_board.c stub_oled.c "${LOGIC[@]}" "$SRC/run_timer.c" "$SRC/display.c")

$CC "${CFLAGS[@]}" "${INC[@]}" "${ONE_LAP[@]}" -o "$BUILD/test_one_lap" || exit 1
run_case "one lap" ./"$BUILD/test_one_lap"

$CC "${CFLAGS[@]}" -DMOTOR_TRIM=60 "${INC[@]}" "${ONE_LAP[@]}" -o "$BUILD/test_one_lap_trim" || exit 1
run_case "one lap motor trim" ./"$BUILD/test_one_lap_trim"

$CC "${CFLAGS[@]}" "${INC[@]}" test_debug_mode.c stub_board.c "${LOGIC[@]}" -o "$BUILD/test_debug_mode" || exit 1
run_case "steering / start / stop" ./"$BUILD/test_debug_mode"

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