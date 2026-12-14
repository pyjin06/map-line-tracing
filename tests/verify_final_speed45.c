#include <assert.h>
#include "firmware.inc"

typedef struct {
    int sign;
    uint32_t zero_at;
    bool powered;
} GuardCheck;

static GuardCheck checked[2];

static void check_guard(GuardCheck *state, int pwm) {
    assert(pwm >= -399 && pwm <= 399);
    if (pwm) {
        int sign = pwm > 0 ? 1 : -1;
        if (state->sign && state->sign != sign)
            assert(!state->powered && mock_tick - state->zero_at >= 10U);
        state->sign = sign;
        state->powered = true;
    } else if (state->powered) {
        state->zero_at = mock_tick;
        state->powered = false;
    }
}

static void tick(uint8_t ir, unsigned keys) {
    mock_sensors(ir);
    if (keys & 1U) gpio_g.IDR &= ~GPIO_PIN_4;
    if (keys & 2U) gpio_g.IDR &= ~GPIO_PIN_5;
    host_step();
    int left = htim8.compare[TIM_CHANNEL_2] - htim8.compare[TIM_CHANNEL_1];
    int right = htim1.compare[TIM_CHANNEL_1] - htim1.compare[TIM_CHANNEL_2];
    assert(!htim8.compare[TIM_CHANNEL_2] || !htim8.compare[TIM_CHANNEL_1]);
    assert(!htim1.compare[TIM_CHANNEL_1] || !htim1.compare[TIM_CHANNEL_2]);
    assert(left == htim8.compare[TIM_CHANNEL_4] - htim8.compare[TIM_CHANNEL_3]);
    assert(right == htim1.compare[TIM_CHANNEL_3] - htim1.compare[TIM_CHANNEL_4]);
    check_guard(&checked[0], left);
    check_guard(&checked[1], right);
    ++mock_tick;
}

static void ir_for(uint8_t raw, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(raw, 0);
}

static void idle(void) {
    mock_running = 0;
    ir_for(6, 50);
}

static const uint8_t course_ir[] = {6, 12, 3, 6, 12, 6, 12, 3, 6, 15, 2, 6, 12, 6, 15};
static const uint16_t course_ms[] = {170, 16, 18, 18, 15, 40, 16, 16, 15, 8, 6, 28, 16, 60, 3};

static void print_tick(uint8_t raw) {
    tick(raw, 0);
    printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
           requested_left, requested_right, applied_left34, applied_right34, drive_calls,
           finish_calls, mock_running, (int)course.phase, (int)course.fault,
           upper_turn.active, upper_turn.blocked_stripe);
}

static void parity_output(unsigned modes) {
    for (unsigned mode = 0; mode < modes; ++mode) {
#ifdef REFERENCE44
        selected_turn44 = mode == 0U;
#else
        panel.mode = (uint8_t)mode;
#endif
        idle();
        mock_running = 1;
        for (unsigned i = 0; i < sizeof(course_ir); ++i)
            for (unsigned ms = 0; ms < course_ms[i]; ++ms) print_tick(course_ir[i]);
        idle();
        mock_running = 1;
        /* 1111 at the start and every other IR pattern before the finish. */
        for (unsigned i = 0; i < 32U; ++i) print_tick(15);
        for (uint8_t raw = 0; raw < 15U; ++raw)
            for (unsigned ms = 0; ms < 12U; ++ms) print_tick(raw);
        print_tick(15);
    }
}

#ifndef REFERENCE44
static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 50);
}

#ifdef RACING_LINE46_H
enum { CHECK_MODE_COUNT = LINE46_COUNT };
#else
enum { CHECK_MODE_COUNT = SPEED45_COUNT };
#endif

static void check_panel(void) {
    assert(panel.mode == 0U && !panel.delayed_finish);
    idle();
    for (uint8_t n = 1; n < CHECK_MODE_COUNT; ++n) {
        press(1, 100);
        assert(panel.mode == n && panel.keys.page == 0U);
    }
    press(1, 100);
    assert(panel.mode == 0U);
    press(1, 850);
    assert(panel.mode == CHECK_MODE_COUNT - 1);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 700U) ==
           (panel.mode >= 10U ? LED_BLUE : 0));
    unsigned pulses = panel.mode % 10U;
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 1000U + (pulses - 1U)*260U) == LED_WHITE);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 1000U + pulses*260U) == 0);
    press(1, 100);
    assert(panel.mode == 0U);
    press(2, 100);
    assert(panel.keys.page == 1U);
    press(2, 850);
    assert(panel.keys.page == 0U && panel.delayed_finish);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 3700U) == LED_YELLOW);
    press(1, 100);
    assert(panel.mode == 1U && panel.delayed_finish);
}

static void check_delayed_finish(void) {
    int before = finish_calls;
    mock_running = 1;
    ir_for(6, 6998);
    ir_for(15, 6);
    assert(mock_running && finish_calls == before);
    tick(6, 0);
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1);
    idle();
    mock_running = 1;
    ir_for(6, 7000);
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 2);
    idle();
    assert(panel.keys.page == 1U && diag33.finish_called);
    press(2, 850);
    press(1, 850);
    assert(panel.mode == 0U && !panel.delayed_finish);
}

static void check_hold_and_reset(void) {
    mock_running = 1;
    for (unsigned i = 0; i < 8U; ++i) ir_for(course_ir[i], course_ms[i]);
    assert(upper_turn.active && diag33.upper_seen && !diag33.upper_used);
    ir_for(6, 10);
    assert(!diag33.upper_used); /* 10ms guard would also zero the unheld request. */
    tick(6, 1);
    assert(diag33.upper_used && panel.mode == 0U && !compare_turn_pwm45);
    ir_for(15, 130);
    assert(mock_running && !upper_turn.active && upper_turn.blocked_stripe);
    tick(6, 0);
    tick(15, 0);
    assert(!mock_running && diag33.finish_called);
    idle();
    const uint32_t t = panel.keys.epoch + 650U;
    assert(panel.keys.page == 1U);
    for (unsigned i = 0; i < 4U; ++i)
        assert(panel_led45(&panel, &diag33, t + i*600U) == LED_GREEN);

    mock_running = 1;
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1); /* Mode keys are ignored in motion. */
    assert(panel.mode == 0U);
#ifdef RACING_LINE46_H
    assert(run_line46 == LINE46_BASE);
#else
    assert(run_speed45 == &speed_profiles45[0]);
#endif
    assert(!diag33.fault && !diag33.upper_seen && !diag33.upper_used && !diag33.finish_called);
    assert(!upper_turn.active && !upper_turn.blocked_stripe && !finish_armed);
}

#ifndef RACING_LINE46_H
static void check_preparation_reset(void) {
    idle();
    panel.mode = 9U;
    mock_running = 1;
    ir_for(6, 10);
    ir_for(2, 10);
    assert(requested_right == 0);
    tick(3, 0);
    assert(requested_right == -399 && applied_right34 == -399);
    idle();
    mock_running = 1;
    tick(2, 0);
    assert(requested_right == INNER_PWM);
}
#endif

#ifdef RACING_LINE46_H
static void begin_line(LineMode46 mode, CoursePhase phase) {
    idle();
    panel.mode = (uint8_t)mode;
    mock_running = 1;
    tick(6, 0);
    assert(run_line46 == mode && !line_state46.arc.side);
    course_phase(&course, phase, mock_tick);
}

static void request_is(int left, int right) {
    assert(requested_left == left && requested_right == right);
}

static void check_racing_lines(void) {
    begin_line(LINE46_INSIDE, BOTTOM_LEFTS);
    ir_for(12, ARC46_CONFIRM_MS + 1U);
    tick(6, 0);
    request_is(INSIDE46_CENTER_PWM, PWM_MAX);
    ir_for(2, INSIDE46_TARGET_MS);
    request_is(PWM_MAX, PWM_MAX);
    tick(2, 0);
    request_is(PWM_MAX, INNER_PWM);
    tick(6, 0);
    request_is(PWM_MAX, PWM_MAX);

    begin_line(LINE46_INSIDE, LOWER_U);
    ir_for(3, ARC46_CONFIRM_MS + 1U);
    tick(6, 0);
    request_is(PWM_MAX, INSIDE46_CENTER_PWM);
    tick(4, 0);
    request_is(PWM_MAX, PWM_MAX);
    course_fallback(&course, COURSE_CONFLICT, mock_tick);
    tick(4, 0);
    request_is(INNER_PWM, PWM_MAX);

    begin_line(LINE46_LINK, DEPART);
    ir_for(3, ARC46_CONFIRM_MS + 1U);
    tick(6, 0);
    request_is(PWM_MAX, 0);
    tick(2, 0);
    request_is(PWM_MAX, 0);
    tick(4, 0);
    request_is(INNER_PWM, PWM_MAX);
    ir_for(12, ARC46_CONFIRM_MS + 1U);
    ir_for(6, LINK46_WINDOW_MS - 1U);
    request_is(0, PWM_MAX);
    tick(6, 0);
    request_is(PWM_MAX, PWM_MAX);
    tick(4, 0);
    request_is(INNER_PWM, PWM_MAX);

    begin_line(LINE46_CORNERS, BOTTOM_LEFTS);
    ir_for(12, 12U);
    request_is(ORDINARY46_INNER_PWM, PWM_MAX);
    ir_for(14, ORDINARY46_WINDOW_MS - 12U);
    request_is(ORDINARY46_INNER_PWM, PWM_MAX);
    tick(12, 0);
    request_is(-PWM_MAX, PWM_MAX);
    tick(8, 0);
    request_is(-PWM_MAX, PWM_MAX);
    course_fallback(&course, COURSE_CONFLICT, mock_tick);
    tick(14, 0);
    request_is(-PWM_MAX, PWM_MAX);

    begin_line(LINE46_TREND, DEPART);
    ir_for(6, TREND46_CONFIRM_MS);
    tick(2, 0);
    request_is(PWM_MAX, TREND46_GROW_PWM);
    ir_for(2, TREND46_WINDOW_MS);
    request_is(PWM_MAX, INNER_PWM);
    ir_for(3, TREND46_CONFIRM_MS);
    tick(2, 0);
    request_is(PWM_MAX, TREND46_RETURN_PWM);
    ir_for(1, TREND46_CONFIRM_MS);
    tick(3, 0);
    request_is(PWM_MAX, TREND46_PAIR_RETURN_PWM);
    tick(7, 0);
    request_is(PWM_MAX, -PWM_MAX);
    course_phase(&course, UPPER_U, mock_tick);
    ir_for(6, TREND46_CONFIRM_MS + 1U);
    tick(2, 0);
    request_is(PWM_MAX, INNER_PWM);
}
#endif

#endif

int main(int argc, char **argv) {
    (void)argv;
    mock_sensors(6);
    host_init();
    if (argc > 1) {
        parity_output(argc > 2 ? 1U : 2U);
        return 0;
    }
#ifndef REFERENCE44
    check_panel();
    check_delayed_finish();
    check_hold_and_reset();
#ifdef RACING_LINE46_H
    check_racing_lines();
    puts("46 inside/link/corner/trend transitions passed.");
#else
    check_preparation_reset();
#endif
    puts("Panel, finish gate, applied hold diagnostic, reset and reversal guard passed.");
#endif
    return 0;
}
