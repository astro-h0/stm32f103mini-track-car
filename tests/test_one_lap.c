/* Single-lap integration with real motor, timer and OLED implementations. */
#include <stdio.h>
#include <string.h>

#include "app.h"
#include "board.h"
#include "config.h"
#include "display.h"
#include "run_timer.h"

void stub_advance(uint32_t ms);
void stub_set_mask(uint8_t mask);
void stub_set_key(int pressed);
int16_t stub_pwm(uint8_t ch);
int stub_braked(uint8_t ch);
int stub_beep(void);
const uint8_t *stub_oled_fb(void);
void stub_oled_reset(void);

#define FB_SIZE (128u * 8u)
#define FB_PAGE 128u
#define ARM_TICKS_MS \
    (((KEY_DEBOUNCE_MS + CONTROL_PERIOD_MS - 1u) / CONTROL_PERIOD_MS) * CONTROL_PERIOD_MS)

static int s_checks;
static int s_fails;

static void check(int ok, const char *expression, int line)
{
    s_checks++;
    if (!ok) {
        printf("FAIL line %d: %s (state=%d laps=%u time=%lu)\n",
               line, expression, (int)app_state(),
               (unsigned)app_fwd_laps(), (unsigned long)millis());
        s_fails++;
    }
}

#define CHECK(condition) check((condition) != 0, #condition, __LINE__)

static void feed(uint8_t mask, uint32_t duration_ms)
{
    uint32_t elapsed;

    stub_set_mask(mask);
    for (elapsed = 0u; elapsed < duration_ms; elapsed += CONTROL_PERIOD_MS) {
        stub_advance(CONTROL_PERIOD_MS);
        app_tick();
    }
}

/* Time area is y=0..15 (pages 0..1); status bar is y=56..63 (page 7).
 * Telemetry rows in between may legitimately keep updating after STOP. */
static int same_time_status(const uint8_t *a, const uint8_t *b)
{
    return memcmp(a, b, 2u * FB_PAGE) == 0 &&
           memcmp(a + 7u * FB_PAGE, b + 7u * FB_PAGE, FB_PAGE) == 0;
}

static uint32_t begin_run(uint8_t mask)
{
    stub_set_mask(mask);
    stub_set_key(0);
    stub_oled_reset();
    app_init();
    app_tick();
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(millis()) == 0u);
    CHECK(stub_pwm(0) == 0);
    CHECK(stub_pwm(1) == 0);

    feed(mask, INIT_MS);
    CHECK(app_state() == ST_ARM);
    CHECK(run_timer_is_running() == 0u);
    CHECK(stub_pwm(0) == 0);
    CHECK(stub_pwm(1) == 0);

    /* One-lap mode waits for the start key; no timeout auto-start. */
    feed(mask, START_DELAY_MS);
    CHECK(app_state() == ST_ARM);
    CHECK(run_timer_is_running() == 0u);

    /* Press K1 and hold through debounce. */
    stub_set_key(1);
    feed(mask, ARM_TICKS_MS);
    stub_set_key(0);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);
    CHECK(run_timer_is_running() == 1u);
    CHECK(run_timer_elapsed_ms(millis()) == 0u);
    return millis();
}

static void check_brake(void)
{
    /* Direction 11 and enable PWM high on BOTH wheels, including with trim. */
    CHECK(stub_braked(0));
    CHECK(stub_braked(1));
}

static uint32_t finish_run(uint32_t start_ms)
{
    uint32_t elapsed;
    uint8_t framebuffer[FB_SIZE];

    feed(0x07u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_STOP);
    CHECK(app_fwd_laps() == 1u);
    CHECK(app_fault_code() == 0u);
    check_brake();
    elapsed = millis() - start_ms;
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(millis()) == elapsed);

    /* The crossing tick must already show the exact final time and STOP. */
    memcpy(framebuffer, stub_oled_fb(), sizeof(framebuffer));
    display_show_time(elapsed);
    display_show_status("STOP");
    CHECK(same_time_status(framebuffer, stub_oled_fb()));

    feed(0x07u, BRAKE_HOLD_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_DONE);
    CHECK(app_fwd_laps() == 1u);
    CHECK(run_timer_elapsed_ms(millis()) == elapsed);
    check_brake();
    return elapsed;
}

static void test_departure_and_latched_stop(void)
{
    uint32_t start_ms = begin_run(0x07u);
    uint32_t frozen;
    uint8_t mask;
    uint8_t framebuffer[FB_SIZE];

    printf("one lap: key start, departure, crossing tick, latched brake, frozen OLED\n");
    feed(0x07u, SOFT_START_MS + 100u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);
    CHECK(stub_pwm(0) > 0);
    CHECK(stub_pwm(1) > 0);
    CHECK(!stub_braked(0));
    CHECK(!stub_braked(1));

    CHECK(run_timer_is_running() == 1u);
    CHECK(run_timer_elapsed_ms(millis()) == millis() - start_ms);
    memcpy(framebuffer, stub_oled_fb(), sizeof(framebuffer));

    /* Leave the start cross and hold the lane past rearm and minimum lap time. */
    feed(0x02u, ONE_LAP_MIN_MS + 100u);
    CHECK(memcmp(framebuffer, stub_oled_fb(), 2u * FB_PAGE) != 0);
    for (mask = 0u; mask < 0x07u; mask++) {
        feed(mask, CONTROL_PERIOD_MS);
        CHECK(app_state() == ST_RUN_FWD);
        CHECK(app_fwd_laps() == 0u);
    }

    /* Input changes between ticks are handled at the next control tick. */
    stub_set_mask(0x07u);
    stub_advance(CONTROL_PERIOD_MS - 1u);
    app_tick();
    CHECK(app_state() == ST_RUN_FWD);
    stub_advance(1u);
    app_tick();
    CHECK(app_state() == ST_STOP);
    CHECK(app_fwd_laps() == 1u);
    check_brake();
    frozen = millis() - start_ms;
    CHECK(run_timer_is_running() == 0u);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
    memcpy(framebuffer, stub_oled_fb(), sizeof(framebuffer));
    display_show_time(frozen);
    display_show_status("STOP");
    CHECK(same_time_status(framebuffer, stub_oled_fb()));

    feed(0x07u, BRAKE_HOLD_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_DONE);
    stub_set_key(1);
    for (mask = 0u; mask <= 0x07u; mask++) {
        feed(mask, TELEMETRY_PERIOD_MS * 2u);
        CHECK(app_state() == ST_DONE);
        CHECK(app_fwd_laps() == 1u);
        CHECK(run_timer_is_running() == 0u);
        CHECK(run_timer_elapsed_ms(millis()) == frozen);
        CHECK(same_time_status(framebuffer, stub_oled_fb()));
        check_brake();
    }
    feed(0x02u, BEEP_DONE_MS + CONTROL_PERIOD_MS);
    CHECK(stub_beep() == 0);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
    check_brake();
    stub_set_key(0);
}

static void test_start_on_lane(void)
{
    uint32_t start_ms = begin_run(0x02u);

    printf("one lap: start on the lane and brake on the first crossing\n");
    feed(0x02u, ONE_LAP_MIN_MS + 100u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(finish_run(start_ms) == ONE_LAP_MIN_MS + 100u + CONTROL_PERIOD_MS);
}

static void test_rearm_and_min_time(void)
{
    uint32_t start_ms = begin_run(0x07u);

    printf("one lap: rearm needs continuous clear, early crossings are ignored\n");
    /* Still sitting on the start cross: never arm. */
    feed(0x07u, 100u);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);

    /* Only 100ms clear (< CROSS_REARM_MS), then back to all-black: ignore
     * and restart the clear timer instead of stopping at the start cross. */
    feed(0x06u, 100u);
    feed(0x07u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);

    /* Continuous clear for CROSS_REARM_MS arms the finish detector. */
    feed(0x06u, CROSS_REARM_MS + CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);

    /* Armed but before ONE_LAP_MIN_MS: an all-black tick must not stop. */
    CHECK(millis() - start_ms < ONE_LAP_MIN_MS);
    feed(0x07u, CONTROL_PERIOD_MS);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);

    /* Past the minimum lap time with continuous clear, the next cross stops. */
    feed(0x06u, ONE_LAP_MIN_MS);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(run_timer_elapsed_ms(millis()) == millis() - start_ms);
    finish_run(start_ms);
}

static void test_clock_wrap(void)
{
    uint32_t target_ms = UINT32_MAX - INIT_MS - START_DELAY_MS - ARM_TICKS_MS - 1000u;
    uint32_t start_ms;
    uint32_t frozen;

    printf("one lap: control schedule, rearm and timer across millis wrap\n");
    stub_advance(target_ms - millis());
    start_ms = begin_run(0x07u);
    feed(0x07u, SOFT_START_MS);
    feed(0x02u, 1500u);
    CHECK(millis() < start_ms);
    CHECK(app_state() == ST_RUN_FWD);
    CHECK(app_fwd_laps() == 0u);
    frozen = finish_run(start_ms);
    feed(0x07u, 500u);
    CHECK(run_timer_elapsed_ms(millis()) == frozen);
    check_brake();
}

int main(void)
{
    test_departure_and_latched_stop();
    test_start_on_lane();
    test_rearm_and_min_time();
    test_clock_wrap();
    printf("test_one_lap: %s (%d checks, %d failures)\n",
           s_fails ? "FAIL" : "PASS", s_checks, s_fails);
    return s_fails ? 1 : 0;
}