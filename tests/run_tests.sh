#!/usr/bin/env bash
# PC 端逻辑测试（不依赖 make，本机 MinGW gcc 即可）
#
#   bash tests/run_tests.sh
set -u
cd "$(dirname "$0")" || exit 1

CC="${CC:-gcc}"
CFLAGS=(-std=c99 -Wall -Wextra -Werror -O1 -DB2_DIRECT_START_SLOW=0 -DB2_DEBUG_STOP_ON_BLACK=0 -DB2_IGNORE_FIRST_ALLBLACK=0)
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

LOGIC=("$SRC/route.c" "$SRC/motor.c" "$SRC/ir_sensor.c" "$SRC/telemetry.c" "$SRC/app.c")
BASIC_OLED=(test_basic_oled.c stub_board.c stub_oled.c "${LOGIC[@]}" "$SRC/run_timer.c" "$SRC/display.c")
BASIC_TURN=(test_basic_turn.c stub_board.c stub_oled.c "${LOGIC[@]}" "$SRC/run_timer.c" "$SRC/display.c")
BASIC_CLIMB=(test_basic_climb.c stub_board.c stub_oled.c "${LOGIC[@]}" "$SRC/run_timer.c" "$SRC/display.c")

$CC "${CFLAGS[@]}" "${INC[@]}" test_route.c "$SRC/route.c" -o "$BUILD/test_route" || exit 1
run_case "route table" ./"$BUILD/test_route"

$CC "${CFLAGS[@]}" "${INC[@]}" "${BASIC_OLED[@]}" -o "$BUILD/test_basic_oled" || exit 1
run_case "basic oled" ./"$BUILD/test_basic_oled"

$CC "${CFLAGS[@]}" "${INC[@]}" "${BASIC_TURN[@]}" -o "$BUILD/test_basic_turn" || exit 1
run_case "basic turn" ./"$BUILD/test_basic_turn"

$CC "${CFLAGS[@]}" "${INC[@]}" "${BASIC_CLIMB[@]}" -o "$BUILD/test_basic_climb" || exit 1
run_case "basic climb" ./"$BUILD/test_basic_climb"

$CC "${CFLAGS[@]}" "${INC[@]}" test_debug_mode.c stub_board.c "${LOGIC[@]}" -o "$BUILD/test_debug_mode" || exit 1
run_case "steering / start / straight pass" ./"$BUILD/test_debug_mode"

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