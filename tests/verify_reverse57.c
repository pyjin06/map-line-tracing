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

static void parity_output(void) {
#ifdef REFERENCE55
    panel.mode = 3U;
#else
    panel.mode = 0U;
#endif
    panel.delayed_finish = false;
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

#ifndef REFERENCE55
static void begin57(unsigned mode, bool delay) {
    idle();
    panel.mode = (uint8_t)mode;
    panel.delayed_finish = delay;
    mock_running = 1;
}

static void request_is(int left, int right) {
    if (requested_left != left || requested_right != right)
        fprintf(stderr, "Mode %u at tick %lu: requested %d/%d, expected %d/%d\n",
                (unsigned)run_mode57, (unsigned long)mock_tick, requested_left, requested_right, left, right);
    assert(requested_left == left && requested_right == right);
}

static void inner_is(bool left, int pwm) {
    request_is(left ? pwm : 399, left ? 399 : pwm);
}

static void check_pwm_table(void) {
    const int left[] = {-300,-350,-325,-275,-250,-200,-300,-300,-300,-300,-300,-399};
    const int right[] = {-300,-350,-325,-275,-250,-200,-300,-300,-300,-300,-399,-300};
    const uint8_t strong[] = {8,12,14,1,3,7};
    const uint8_t ambiguous[] = {5,9,10,11,13};
    for (unsigned mode = 0; mode < MODE57_COUNT; ++mode) {
        begin57(mode, false);
        ir_for(6, 155);
        request_is(399, 399);
        for (unsigned i = 0; i < sizeof(strong); ++i) {
            tick(strong[i], 0);
            bool is_left = i < 3U;
            int pwm = is_left ? left[mode] : right[mode];
            if (mode == MODE57_PATTERN && i % 3U == 0U) pwm = -399;
            if (mode == MODE57_PATTERN && i % 3U == 2U) pwm = -200;
            inner_is(is_left, pwm);
            tick(6, 0);
            request_is(399, 399);
        }
        for (unsigned side = 0; side < 2U; ++side) {
            bool is_left = side == 0U;
            tick(is_left ? 4U : 2U, 0);
            inner_is(is_left, mode == 7U ? 320 : 270);
            tick(0, 0);
            inner_is(is_left, -399);
            tick(6, 0);
        }
        for (unsigned i = 0; i < sizeof(ambiguous); ++i) {
            tick(ambiguous[i], 0);
            assert((requested_left == -399 && requested_right == 399) ||
                   (requested_left == 399 && requested_right == -399));
        }
    }
}

static void check_priority_and_reset(void) {
    for (unsigned side = 0; side < 2U; ++side) {
        bool left = side == 0U;
        uint8_t edge = left ? 8U : 1U, pair = left ? 12U : 3U;
        uint8_t wide = left ? 14U : 7U, weak = left ? 4U : 2U;
        begin57(8, false);
        ir_for(6, 155);
        ir_for(pair, 3);
        tick(wide, 0);
        inner_is(left, -300);
        ir_for(pair, 11);
        assert((left ? applied_left34 : applied_right34) == -300);
        for (unsigned n = 0; n < 16U; ++n) {
            tick(wide, 0);
            inner_is(left, 270);
            assert((left ? applied_left34 : applied_right34) == (n < 10U ? 0 : 270));
        }
        tick(wide, 0);
        inner_is(left, -300);
        begin57(8, false);
        tick(wide, 0);
        inner_is(left, -300);

        begin57(9, false);
        ir_for(6, 4);
        for (unsigned n = 0; n < 18U; ++n) {
            tick(weak, 0);
            inner_is(left, 180);
        }
        tick(weak, 0);
        inner_is(left, 270);
        ir_for(edge, 4);
        for (unsigned n = 0; n < 18U; ++n) {
            tick(pair, 0);
            inner_is(left, -180);
        }
        tick(pair, 0);
        inner_is(left, -300);
        tick(weak, 0);
        inner_is(left, 340);
        begin57(9, false);
        tick(weak, 0);
        inner_is(left, 270);
    }

    begin57(9, false);
    ir_for(6, 155);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active);
    request_is(399, -300);
    tick(6, 0);
    request_is(399, 0);
    int finishes = finish_calls;
    tick(15, 0);
    assert(upper_turn.blocked_stripe && finish_calls == finishes);
}

static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 55);
}

static void check_panel(void) {
    assert(MODE57_COUNT == 12 && panel.mode == 0 && panel.delayed_finish);
    idle();
    for (unsigned i = 1; i <= MODE57_COUNT; ++i) {
        press(1, 100);
        assert(panel.mode == i % MODE57_COUNT);
        uint32_t at = panel.keys.epoch;
        assert(panel_led45(&panel, &diag33, at) == LED_CYAN);
        assert(panel_led45(&panel, &diag33, at + 700U) == (panel.mode >= 10U ? LED_BLUE : 0));
        for (unsigned n = 0; n < panel.mode % 10U; ++n)
            assert(panel_led45(&panel, &diag33, at + 1000U + n*260U) == LED_WHITE);
        assert(panel_led45(&panel, &diag33, at + 1000U + (panel.mode % 10U)*260U) == 0);
    }
    press(1, 800);
    assert(panel.mode == 11);
    press(1, 800);
    assert(panel.mode == 10);
    press(2, 800);
    assert(!panel.delayed_finish && panel.mode == 10);
    assert(panel_led45(&panel, &diag33, panel.keys.epoch + 3700U) == LED_GREEN);
    press(2, 800);
    assert(panel.delayed_finish);
    mock_running = 1;
    press(1, 100);
    assert(run_mode57 == 10 && panel.mode == 10 && finish_delay45 == 7000);
    assert((gpio_e.ODR & 0x1CU) == LED_WHITE);
}

static void tick_at(uint32_t now, uint8_t raw) {
    assert(now >= mock_tick);
    mock_tick = now;
    tick(raw, 0);
}

static void check_finish_boundary(void) {
    for (uint32_t edge = 6999; edge <= 7001; ++edge) {
        begin57(0, true);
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
    begin57(0, false);
    ir_for(6, 151U);
    int before = finish_calls;
    tick(15, 0);
    assert(finish_calls == before + 1 && diag33.finish_called);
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
#ifndef REFERENCE55
    check_panel();
    check_pwm_table();
    check_priority_and_reset();
    check_finish_boundary();
    puts("57: 12 profiles, overlay priority, 10ms guard, restart, panel and finish boundary passed.");
#endif
    return 0;
}
