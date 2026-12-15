#include <assert.h>
#include "firmware.inc"

typedef struct {
    int sign;
    uint32_t zero_at;
    bool powered;
} GuardCheck;

static GuardCheck checked[4];
static int written[4];

static int signed_pwm(const TIM_HandleTypeDef *timer, unsigned forward, unsigned reverse) {
    int f = timer->compare[forward], r = timer->compare[reverse];
    assert(f >= 0 && r >= 0 && f <= PWM_MAX && r <= PWM_MAX);
    assert(!(f && r));
    return f - r;
}

static void tick(uint8_t ir, unsigned keys) {
    mock_sensors(ir);
    if (keys & 1U) gpio_g.IDR &= ~GPIO_PIN_4;
    if (keys & 2U) gpio_g.IDR &= ~GPIO_PIN_5;
    host_step();
    written[0] = signed_pwm(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1);
    written[1] = signed_pwm(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3);
    written[2] = signed_pwm(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2);
    written[3] = signed_pwm(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4);
    for (unsigned i = 0; i < 4U; ++i) {
        GuardCheck *g = &checked[i];
        int sign = motor_sign(written[i]);
        if (sign) {
            if (g->sign && g->sign != sign)
                assert(!g->powered && mock_tick - g->zero_at >= REVERSAL_OFF_MS);
            g->sign = sign;
            g->powered = true;
        } else if (g->powered) {
            g->powered = false;
            g->zero_at = mock_tick;
        }
    }
    ++mock_tick;
}

static void ir_for(uint8_t raw, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(raw, 0);
}

static void idle(void) {
    mock_running = 0;
    ir_for(6, 50);
}

static void trace_tick(uint8_t raw) {
    tick(raw, 0);
    printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
           requested_left, requested_right, written[0], written[1], written[2], written[3],
           drive_calls, finish_calls, mock_running, (int)course.phase,
           upper_turn.active, upper_turn.blocked_stripe);
}

static void parity_output(void) {
    const uint8_t course_ir[] = {6, 12, 3, 6, 12, 6, 12, 3, 6, 15, 2, 6, 12, 6, 15};
    const uint16_t course_ms[] = {170, 16, 18, 18, 15, 40, 16, 16, 15, 8, 6, 28, 16, 60, 3};
#ifdef REFERENCE44
    selected_turn44 = true;
#endif
    idle();
    mock_running = 1;
    for (unsigned i = 0; i < sizeof(course_ir); ++i)
        for (unsigned ms = 0; ms < course_ms[i]; ++ms) trace_tick(course_ir[i]);
    idle();
    mock_running = 1;
    for (unsigned i = 0; i < 32U; ++i) trace_tick(15);
    for (uint8_t raw = 0; raw < 15U; ++raw)
        for (unsigned ms = 0; ms < 12U; ++ms) trace_tick(raw);
    trace_tick(15);
    assert(finish_calls == 2);
}

#ifndef REFERENCE44
static void request_is(int left, int right) {
    assert(requested_left == left && requested_right == right);
}

static void advance_counts(int left_rear, int right_rear, int left_front, int right_front) {
    htim2.counter = (uint16_t)(htim2.counter + left_rear);
    htim3.counter = (uint16_t)(htim3.counter - right_rear);
    htim4.counter = (uint16_t)(htim4.counter + left_front);
    htim5.counter = (uint16_t)(htim5.counter - right_front);
}

static void center_tick(int left, int right) {
    advance_counts(left, right, left, right);
    tick(6, 0);
}

static void start_mode(unsigned mode) {
    idle();
    selected_balance52 = (uint8_t)mode;
    mock_running = 1;
    tick(6, 0);
    assert(straight_balance52.samples == 0);
}

static void enter_window(int left, int right) {
    for (unsigned i = 0; i < 30U; ++i) {
        center_tick(left, right);
        request_is(399, 399);
    }
    center_tick(left, right);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1);
    ir_for(6, 50U);
}

static void check_modes(void) {
    static const int caps[] = {0, 15, 30, 50};
    assert(selected_balance52 == 0 && MODE52_COUNT == 4);
    idle();
    for (unsigned i = 1; i <= MODE52_COUNT; ++i) {
        press_key2();
        assert(selected_balance52 == i % MODE52_COUNT);
    }
    for (unsigned mode = 0; mode < MODE52_COUNT; ++mode) {
        start_mode(mode);
        assert(run_balance_limit52 == caps[mode]);
        htim2.counter = htim4.counter = 65520U;
        htim3.counter = htim5.counter = 20U;
        enter_window(6, 4);  /* Both positive and negative 16-bit wrap. */
        request_is(399 - caps[mode], 399);
        assert(written[0] == 399 - caps[mode] && written[2] == 399);
        tick(2, 0);
        request_is(399, 270);
        assert(straight_balance52.samples == 0);
        enter_window(4, 6);
        request_is(399, 399 - caps[mode]);
        assert(written[0] == 399 && written[2] == 399 - caps[mode]);
    }
    press_key2();
    assert(selected_balance52 == 3 && run_balance_limit52 == 50);
}

static void check_rolling_window(void) {
    start_mode(3);
    enter_window(5, 4);
    request_is(349, 399);
    for (unsigned i = 0; i < 15U; ++i) center_tick(4, 4);
    request_is(367, 399);
    for (unsigned i = 0; i < 15U; ++i) center_tick(4, 4);
    request_is(399, 399);
    for (unsigned i = 0; i < 3U; ++i) center_tick(5, 4);
    request_is(399, 399);  /* Three counts per wheel are inside the deadband. */
    ++mock_tick;
    center_tick(6, 4);
    request_is(399, 399);
    assert(straight_balance52.samples == 1);
}

static void check_faults(void) {
    start_mode(3);
    enter_window(6, 4);
    request_is(349, 399);
    advance_counts(6, -4, 6, 4);
    tick(6, 0);
    request_is(399, 399);
    assert(straight_balance52.samples == 0);
    enter_window(6, 4);
    request_is(349, 399);
    advance_counts(130, 4, 6, 4);
    tick(6, 0);
    request_is(399, 399);
    assert(straight_balance52.samples == 0);

    const int front_faults[] = {0, 3};
    for (unsigned fault = 0; fault < 2U; ++fault) {
        start_mode(3);
        for (unsigned i = 0; i < 40U; ++i) {
            advance_counts(6, 4, front_faults[fault], 4);
            tick(6, 0);
            request_is(399, 399);
        }
    }
}

static void check_priorities(void) {
    start_mode(3);
    enter_window(6, 4);
    ir_for(12, REVERSAL_OFF_MS + 1U);
    request_is(-399, 399);
    assert(written[0] == -399 && straight_balance52.samples == 0);
    for (unsigned i = 0; i <= REVERSAL_OFF_MS; ++i) {
        center_tick(6, 4);
        request_is(399, 399);
        assert(straight_balance52.samples == 0);
        assert(written[0] == (i < REVERSAL_OFF_MS ? 0 : 399));
    }
    enter_window(6, 4);
    request_is(349, 399);

    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active);
    center_tick(6, 4);
    request_is(399, 0);
    assert(straight_balance52.samples == 0);
    int before = finish_calls;
    ir_for(15, TURN44_MAX_MS + 1U);
    assert(!upper_turn.active && upper_turn.blocked_stripe && finish_calls == before);
    tick(6, 0);
    tick(15, 0);
    assert(finish_calls == before + 1 && !mock_running);
}

static void check_tick_wrap(void) {
    StraightBalance52 balance = {0};
    uint16_t counts[4] = {0};
    uint32_t now = UINT32_MAX - 10U;
    for (unsigned i = 0; i < 31U; ++i) {
        int trim = balance_trim52(&balance, counts, now++, 15);
        assert(trim == (i == 30U ? 15 : 0));
        counts[0] += 6U;
        counts[1] -= 4U;
        counts[2] += 6U;
        counts[3] -= 4U;
    }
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
    check_modes();
    check_rolling_window();
    check_faults();
    check_priorities();
    check_tick_wrap();
    puts("52: caps, rolling 30 ms, wrap, deadband, faults, keys, finish and 10 ms reversal checks passed.");
#endif
    return 0;
}
