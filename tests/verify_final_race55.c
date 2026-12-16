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

static void trace_for(uint8_t raw, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) print_tick(raw);
}

static void parity_output(unsigned mode) {
#ifdef REFERENCE44
    (void)mode;
    selected_turn44 = true;
#else
    panel.mode = (uint8_t)mode;
    panel.delayed_finish = false;
#endif
    idle();
    mock_running = 1;
    for (unsigned i = 0; i < sizeof(course_ir); ++i) trace_for(course_ir[i], course_ms[i]);

    idle();
    mock_running = 1;
    trace_for(15, 32);
    for (uint8_t raw = 0; raw < 15U; ++raw) trace_for(raw, 12);
    trace_for(15, 1);

    idle();
    mock_running = 1;
    // Exercise every imported strategy, including strong-to-wide releases and linked arcs.
    const uint8_t ir[] = {6, 4, 6, 2, 8, 12, 4, 6, 14, 6, 12, 14, 6, 1, 3, 2, 6, 3, 7, 6, 0, 6, 15};
    const uint16_t ms[] = {155, 14, 12, 12, 6, 12, 8, 8, 25, 10, 10, 20, 5, 6, 9, 8, 12, 11, 20, 20, 20, 40, 5};
    for (unsigned i = 0; i < sizeof(ir); ++i) trace_for(ir[i], ms[i]);
}

#if !defined(REFERENCE44) && !defined(REFERENCE_CANDIDATE)
static void begin55(unsigned mode, bool delay) {
    idle();
    panel.mode = (uint8_t)mode;
    panel.delayed_finish = delay;
    mock_running = 1;
}

static void tick_at(uint32_t now, uint8_t raw) {
    assert(now >= mock_tick);
    mock_tick = now;
    tick(raw, 0);
}

static int led_color(void) {
    return (int)(gpio_e.ODR & 0x1CU);
}

static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 50);
}

static void check_panel(void) {
    assert(MODE55_COUNT == 8 && panel.mode == 0 && panel.delayed_finish);
    idle();
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 3700U) == LED_YELLOW);
    for (unsigned i = 1; i <= MODE55_COUNT; ++i) {
        press(1, 100);
        unsigned mode = i % MODE55_COUNT;
        assert(panel.mode == mode && panel.keys.page == 0);
        uint32_t pulse = panel.keys.epoch + 1000U;
        for (unsigned n = 0; n < mode; ++n) {
            assert(panel_led45(&panel, &diag33, pulse + n*260U) == LED_WHITE);
            assert(panel_led45(&panel, &diag33, pulse + n*260U + 130U) == 0);
        }
        assert(panel_led45(&panel, &diag33, pulse + mode*260U) == 0);
    }
    press(1, 800);
    assert(panel.mode == 7);
    press(1, 800);
    assert(panel.mode == 6);
    press(2, 800);
    assert(!panel.delayed_finish && panel.mode == 6);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 3700U) == LED_GREEN);
    press(2, 800);
    assert(panel.delayed_finish && panel.mode == 6);
    mock_running = 1;
    press(1, 100);
    press(2, 800);
    assert(panel.mode == 6 && panel.delayed_finish);
    assert(run_mode55 == &race_modes55[6] && finish_delay45 == 7000);
}

static void check_leds(void) {
    static const int colors[] = {
        LED_WHITE, LED_RED, LED_YELLOW, LED_GREEN, LED_GREEN,
        LED_BLUE, LED_PURPLE, LED_CYAN, LED_CYAN, 0
    };
    for (unsigned mode = 0; mode < MODE55_COUNT; ++mode) {
        begin55(mode, true);
        tick(6, 0);
        assert(course.phase == DEPART && led_color() == LED_WHITE);
        ir_for(12, FIRM_MS + 1U);
        assert(course.phase == BOTTOM_LEFTS && led_color() == LED_RED);
        for (unsigned p = DEPART; p <= SENSOR_ONLY; ++p) {
            course_phase(&course, (CoursePhase)p, mock_tick);
            tick(4, 0);  /* Stable weak input leaves every seeded phase in place. */
            assert(course.phase == (CoursePhase)p && led_color() == colors[p]);
        }
    }
    const CoursePhase states[] = {LOWER_EXIT, TOP_LEFTS};
    for (unsigned i = 0; i < 2; ++i) {
        begin55(0, true);
        tick(6, 0);
        uint32_t at = mock_tick;
        course_phase(&course, states[i], at);
        tick_at(at, 4);
        assert(led_color() == colors[states[i]]);
        tick_at(at + 99U, 4);
        assert(led_color() == colors[states[i]]);
        tick_at(at + 100U, 4);
        assert(led_color() == 0);
        tick_at(at + 199U, 4);
        assert(led_color() == 0);
        tick_at(at + 200U, 4);
        assert(led_color() == colors[states[i]]);
    }
}

static void check_finish_boundary(void) {
    for (uint32_t edge = 6999; edge <= 7001; ++edge) {
        begin55(0, true);
        tick(6, 0);
        uint32_t start = run_started_at;
        tick_at(start + 6998U, 6);
        assert(course.phase == SENSOR_ONLY && mock_running);
        int before = finish_calls;
        tick_at(start + edge, 15);
        assert(finish_calls == before + (edge >= 7000U));
        assert(mock_running == (edge < 7000U));
        if (edge == 6999U) {
            ir_for(15, 4U);
            assert(mock_running && finish_calls == before);
            tick(6, 0);
            assert(mock_running && finish_calls == before);
            tick(15, 0);
            assert(!mock_running && finish_calls == before + 1);
        }
    }
    begin55(0, false);
    ir_for(6, 151U);
    int before = finish_calls;
    tick(15, 0);
    assert(finish_calls == before + 1 && diag33.finish_called);
}

static void check_upper_and_diag(void) {
    begin55(0, true);
    tick(6, 0);
    mock_tick = run_started_at + 6986U;
    course_begin(&course, mock_tick);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active && diag33.upper_seen && !diag33.upper_used);
    ir_for(6, 10U);
    assert(!diag33.upper_used);
    tick(6, 0);
    assert(diag33.upper_used && !compare_turn_pwm45);
    int before = finish_calls;
    ir_for(15, 130U);
    assert(mock_running && !upper_turn.active && upper_turn.blocked_stripe && finish_calls == before);
    tick(6, 0);
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1 && diag33.finish_called);
    idle();
    assert(panel.keys.page == 1 && led_color() == LED_BLUE);
    for (unsigned i = 0; i < 4; ++i)
        assert(panel_led45(&panel, &diag33, panel.keys.epoch + 650U + i*600U) == LED_GREEN);
    press(2, 100);
    assert(panel.keys.page == 0);
}

static void check_restart_state(void) {
    begin55(5, true);
    ir_for(6, 8U);
    tick(4, 0);
    assert(requested_left == 0 && requested_right == 399);
    begin55(5, true);
    tick(4, 0);
    assert(requested_left == 270 && requested_right == 399);
    assert(speed_history45.previous == UINT8_MAX);
    assert(!diag33.fault && !diag33.upper_seen && !diag33.upper_used && !diag33.finish_called);
    assert(!upper_turn.active && !upper_turn.blocked_stripe);

    begin55(7, true);
    ir_for(12, 9U);
    tick(6, 0);
    assert(line_state46.arc.side == -1 && requested_left == 0 && requested_right == 399);
    begin55(7, true);
    tick(6, 0);
    assert(!line_state46.arc.side && requested_left == 399 && requested_right == 399);
    begin55(0, true);
    tick(6, 0);
    assert(run_mode55 == &race_modes55[0] && !speed_history45.previous_ms &&
           !line_state46.arc.side && !line_state46.ordinary_active);
}
#endif

int main(int argc, char **argv) {
    mock_sensors(6);
    host_init();
    if (argc > 1) {
        parity_output((unsigned)strtoul(argv[1], NULL, 10));
        return 0;
    }
#if !defined(REFERENCE44) && !defined(REFERENCE_CANDIDATE)
    check_panel();
    check_leds();
    check_finish_boundary();
    check_upper_and_diag();
    check_restart_state();
    puts("55 keys, course LED/blink, finish boundaries/latch, upper intervention, restart and reversal guard passed.");
#endif
    return 0;
}
