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
static void requests(int left, int right) {
    assert(requested_left == left && requested_right == right);
}

static void begin_mode(unsigned mode) {
    idle();
    selected_prep51 = (uint8_t)mode;
    mock_running = 1;
    ir_for(6, 155U);
    assert(run_prep51_ms == prep_limits51[mode] && prep51.stage == PREP51_WAIT_ENTRY);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1);
    ir_for(6, 50U);
}

static void upper_approach(void) {
    ir_for(12, 16U);
    assert(course.phase == BOTTOM_LEFTS);
    ir_for(3, 18U);
    assert(course.phase == LOWER_U);
    ir_for(6, 18U);
    ir_for(12, 15U);
    assert(course.phase == LOWER_EXIT);
    ir_for(6, 40U);
    assert(course.phase == MID_STRAIGHT);
    ir_for(12, 16U);
    assert(course.phase == UPPER_ENTRY && prep51.stage == PREP51_WATCH);
}

static void approach_right(void) {
    ir_for(2, ENTRY_MS + 1U);
    assert(course.u == U_ENTRY);
}

static void check_modes(void) {
    static const unsigned expected[] = {0U, 8U, 16U, 24U};
    assert(selected_prep51 == 0U);
    idle();
    for (unsigned i = 1; i <= MODE51_COUNT; ++i) {
        press_key2();
        assert(selected_prep51 == i % MODE51_COUNT);
    }
    for (unsigned mode = 1; mode < MODE51_COUNT; ++mode) {
        begin_mode(mode);
        assert(run_prep51_ms == expected[mode]);
        upper_approach();
        tick(6, 0);
        requests(399, 399); /* A phase and strong left alone do not qualify. */
        approach_right();
        for (unsigned n = 0; n < expected[mode]; ++n) {
            tick(6, 0);
            requests(399, 0);
        }
        tick(6, 0);
        requests(399, 399);
        assert(prep51.stage == PREP51_USED);
        ir_for(12, 16U);
        approach_right();
        tick(6, 0);
        requests(399, 399);
    }
}

static void check_uncertainty(void) {
    begin_mode(3);
    ir_for(12, 16U);
    approach_right();
    tick(6, 0);
    assert(course.phase == BOTTOM_LEFTS && prep51.stage == PREP51_WAIT_ENTRY);
    requests(399, 399);

    begin_mode(3);
    upper_approach();
    ir_for(7, ENTRY_MS + 1U); /* Wide right alone is ambiguous. */
    tick(6, 0);
    requests(399, 399);

    begin_mode(3);
    upper_approach();
    ir_for(2, ENTRY_MS - 1U);
    tick(6, 0);
    requests(399, 399);

    begin_mode(3);
    upper_approach();
    ir_for(6, PREP51_LEFT_MAX_AGE_MS + 1U);
    approach_right();
    tick(6, 0);
    requests(399, 399);

    begin_mode(3);
    upper_approach();
    approach_right();
    tick(6, 0);
    requests(399, 0);
    tick(4, 0);
    requests(270, 399);
    assert(prep51.stage == PREP51_USED);

    begin_mode(3);
    upper_approach();
    approach_right();
    tick(6, 0);
    requests(399, 0);
    course_fallback(&course, COURSE_NO_LINE, mock_tick);
    tick(6, 0);
    requests(399, 399);
    assert(prep51.stage == PREP51_USED);
}

static void check_guard_and_finish(void) {
    begin_mode(1);
    upper_approach();
    approach_right();
    ir_for(6, 8U);
    tick(3, 0);
    requests(399, -399);
    assert(applied_right34 == 0);
    tick(3, 0);
    assert(applied_right34 == 0);
    tick(3, 0);
    assert(applied_right34 == -399);
    ir_for(3, FIRM_MS - 2U);
    assert(upper_turn.active);
    int before = finish_calls;
    tick(15, 0);
    assert(mock_running && upper_turn.blocked_stripe && finish_calls == before);
    requests(399, 0);

    begin_mode(2);
    upper_approach();
    approach_right();
    ir_for(6, 12U);
    tick(3, 0);
    requests(399, -399);
    assert(applied_right34 == -399);

    begin_mode(2);
    upper_approach();
    approach_right();
    tick(6, 0);
    before = finish_calls;
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1);
    requests(0, 0);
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
    check_uncertainty();
    check_guard_and_finish();
    puts("51 route and IR gates, one-shot modes, legal reversal delay, and upper/finish priority passed.");
#endif
    return 0;
}
