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

static void parity_output(void) {
#ifdef REFERENCE44
    selected_turn44 = true;
#endif
    idle();
    mock_running = 1;
    for (unsigned i = 0; i < sizeof(course_ir); ++i)
        for (unsigned ms = 0; ms < course_ms[i]; ++ms) print_tick(course_ir[i]);
    idle();
    mock_running = 1;
    for (unsigned i = 0; i < 32U; ++i) print_tick(15);
    for (uint8_t raw = 0; raw < 15U; ++raw)
        for (unsigned ms = 0; ms < 12U; ++ms) print_tick(raw);
    print_tick(15);
    assert(finish_calls == 2);
}

#ifndef REFERENCE44
static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 50);
}

static void request_is(int left, int right) {
    assert(requested_left == left && requested_right == right);
}

static void begin_mode(unsigned mode) {
    idle();
    panel.mode = (uint8_t)mode;
    mock_running = 1;
    ir_for(6, 155);
    assert(run_shortcut47 == &shortcut_profiles47[mode]);
    assert(shortcut47.stage == U47_TRACK && !shortcut47.attempted && !shortcut47.blocked_stripe);
}

static void confirm_entry(CoursePhase phase) {
    course_phase(&course, phase == LOWER_U ? BOTTOM_LEFTS : UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS);
    assert(shortcut47.stage == U47_TRACK);
    tick(3, 0);
    assert(course.phase == phase);
}

static void continue_ticks(uint32_t limit, uint8_t raw) {
    while (mock_tick - shortcut47.started <= limit) tick(raw, 0);
}

static void check_panel_and_delay(void) {
    idle();
    assert(panel.mode == 0 && !panel.delayed_finish);
    for (uint8_t mode = 1; mode < SHORTCUT47_COUNT; ++mode) {
        press(1, 100);
        assert(panel.mode == mode);
    }
    press(1, 100);
    assert(panel.mode == 0);
    press(1, 850);
    assert(panel.mode == SHORTCUT47_COUNT - 1);
    press(1, 100);
    assert(panel.mode == 0);
    press(2, 850);
    assert(panel.delayed_finish && panel.mode == 0U);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 3700U) == LED_YELLOW);
    press(1, 100);
    assert(panel.mode == 1 && panel.delayed_finish);
    int before = finish_calls;
    mock_running = 1;
    ir_for(6, 6999);
    ir_for(15, 5);
    assert(mock_running && finish_calls == before);
    tick(6, 0);
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1);
    idle();
    assert(panel.keys.page == 1U && diag33.finish_called);
    press(2, 850);
    assert(!panel.delayed_finish);
}

static void check_profiles(void) {
    for (unsigned mode = 1; mode < SHORTCUT47_COUNT; ++mode) {
        const ShortcutProfile47 *p = &shortcut_profiles47[mode];
        begin_mode(mode);
        confirm_entry(p->target);
        assert(shortcut47.stage == U47_PIVOT);
        request_is(399, -399);
        continue_ticks(PIVOT47_REQUEST_MS, 3);
        assert(shortcut47.stage == U47_ARC);
        request_is(399, p->arc_inner);
        continue_ticks(p->max_ms - 1U, 3);
        assert(shortcut47.stage == U47_ARC);
        tick(3, 0);
        assert(shortcut47.stage == U47_RECOVER);
        request_is(399, -399);
    }
    begin_mode(1);
    confirm_entry(UPPER_U);
    assert(shortcut47.stage == U47_TRACK && upper_turn.active);
    begin_mode(4);
    confirm_entry(LOWER_U);
    assert(shortcut47.stage == U47_TRACK);
    begin_mode(1);
    course_fallback(&course, COURSE_CONFLICT, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(shortcut47.stage == U47_TRACK && !shortcut47.attempted);
}

static void check_pivot_guard_and_acquisition(void) {
    begin_mode(6);
    course_phase(&course, BOTTOM_LEFTS, mock_tick);
    /* Enter with a forward-powered right side to exercise the real 10ms blank. */
    course.cue = FIRM_RIGHT;
    course.cue_at = mock_tick - FIRM_MS;
    tick(3, 0);
    assert(shortcut47.stage == U47_PIVOT && applied_right34 == 0);
    ir_for(3, REVERSAL_OFF_MS - 1U);
    assert(applied_right34 == 0 && shortcut47.reverse_ms == 0);
    tick(3, 0);
    assert(applied_right34 == -399);
    continue_ticks(PIVOT47_REQUEST_MS, 3);
    assert(shortcut47.stage == U47_ARC && shortcut47.reverse_ms == PIVOT47_REQUEST_MS - REVERSAL_OFF_MS);
    request_is(399, 100);
    assert(applied_right34 == 0);

    /* Center, or an edge skipping the matching inner sensor, is insufficient. */
    ir_for(6, 15U);
    ir_for(0, GAP47_LOWER_MS);
    tick(6, 0);
    assert(shortcut47.stage == U47_ARC);
    tick(3, 0);
    assert(shortcut47.stage == U47_ARC);
    ir_for(0, GAP47_LOWER_MS);
    tick(3, 0);
    assert(shortcut47.stage == U47_REACQUIRE && shortcut47.evidence == U47_EDGE);
    ir_for(3, EDGE47_CONFIRM_MS);
    tick(6, 0);
    assert(shortcut47.stage == U47_ARC);

    ir_for(0, GAP47_LOWER_MS);
    ir_for(3, EDGE47_CONFIRM_MS);
    ir_for(2, INNER47_CONFIRM_MS);
    assert(shortcut47.stage == U47_REACQUIRE && shortcut47.evidence == U47_INNER);
    ir_for(6, CENTER47_LOWER_MS);
    assert(shortcut47.stage == U47_REACQUIRE && shortcut47.evidence == U47_CENTER);
    request_is(CENTER47_PWM, CENTER47_PWM);
    tick(6, 0);
    assert(shortcut47.stage == U47_TRACK && shortcut47.attempted);
    request_is(399, 399);
}

static void check_fault_recovery(void) {
    begin_mode(3);
    confirm_entry(LOWER_U);
    continue_ticks(PIVOT47_REQUEST_MS, 3);
    for (unsigned i = 0; i < 100U && course.fault == COURSE_OK; ++i) tick(0, 0);
    assert(course.fault == COURSE_NO_LINE && shortcut47.no_line_fault && shortcut47.stage == U47_ARC);
    for (unsigned i = 0; i < NO_LINE47_GRACE_MS - 1U; ++i) tick(0, 0);
    assert(shortcut47.stage == U47_ARC);
    tick(0, 0);
    assert(shortcut47.stage == U47_RECOVER);
    request_is(399, -399); /* Standard BC399 line loss. */
    ir_for(0, RECOVER47_MAX_MS);
    assert(shortcut47.stage == U47_STOP);
    request_is(0, 0);
    int before = finish_calls;
    ir_for(6, 20);
    tick(15, 0);
    assert(shortcut47.stage == U47_STOP && mock_running && finish_calls == before);
    request_is(0, 0);
    begin_mode(3);

    confirm_entry(LOWER_U);
    course_fallback(&course, COURSE_CONFLICT, mock_tick);
    tick(3, 0);
    assert(shortcut47.stage == U47_RECOVER);
    ir_for(6, RECOVER47_CENTER_MS + 1U);
    assert(shortcut47.stage == U47_TRACK && shortcut47.attempted);
}

static void check_upper_reacquire(void) {
    begin_mode(4);
    confirm_entry(UPPER_U);
    continue_ticks(PIVOT47_REQUEST_MS, 3);
    ir_for(6, 22U);
    ir_for(0, GAP47_UPPER_MS - 1U);
    tick(8, 0);
    assert(shortcut47.stage == U47_ARC);
    ir_for(0, GAP47_UPPER_MS);
    ir_for(8, EDGE47_CONFIRM_MS);
    ir_for(4, INNER47_CONFIRM_MS);
    assert(shortcut47.stage == U47_REACQUIRE && shortcut47.line_side == -1);
    request_is(270, 399);
    ir_for(6, CENTER47_UPPER_MS);
    assert(shortcut47.stage == U47_REACQUIRE);
    tick(6, 0);
    assert(shortcut47.stage == U47_TRACK && shortcut47.attempted);
    request_is(399, 399);
}

static void check_upper_stripe(void) {
    begin_mode(4);
    confirm_entry(UPPER_U);
    assert(shortcut47.stage == U47_PIVOT && upper_turn.active && diag33.upper_seen);
    int before = finish_calls;
    ir_for(15, 125);
    assert(shortcut47.stage == U47_RECOVER && shortcut47.blocked_stripe && mock_running);
    assert(finish_calls == before);
    ir_for(6, RECOVER47_CENTER_MS + 1U);
    assert(shortcut47.stage == U47_TRACK && !shortcut47.blocked_stripe);
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1);
}
#endif

int main(int argc, char **argv) {
    (void)argv;
    mock_sensors(6);
    host_init();
    if (argc > 1) {
        parity_output();
        return 0;
    }
#ifndef REFERENCE44
    check_panel_and_delay();
    check_profiles();
    check_pivot_guard_and_acquisition();
    check_fault_recovery();
    check_upper_reacquire();
    check_upper_stripe();
    puts("47 profile bounds, reacquisition, course loss, fail-stop, stripe and PWM safety checks passed.");
#endif
    return 0;
}
