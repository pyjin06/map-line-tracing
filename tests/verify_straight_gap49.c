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

static void begin_mode(unsigned mode) {
    idle();
    selected_gap49 = (uint8_t)mode;
    mock_running = 1;
    ir_for(6, 155U);
    assert(run_gap49_ms == gap_limits49[mode]);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1);
    ir_for(6, 50U);
}

static void check_limits(void) {
    const uint8_t expected[] = {0U, 4U, 8U, 12U, 20U};
    assert(selected_gap49 == 0U && MODE49_COUNT == 5U);
    idle();
    for (unsigned mode = 1; mode <= MODE49_COUNT; ++mode) {
        press_key2();
        assert(selected_gap49 == mode % MODE49_COUNT);
    }
    for (unsigned mode = 1; mode < MODE49_COUNT; ++mode) {
        begin_mode(mode);
        assert(run_gap49_ms == expected[mode]);
        tick(4, 0); /* Remember a left turn, so baseline loss immediately requests reverse. */
        ir_for(6, 29U);
        tick(0, 0);
        request_is(-399, 399);
        ir_for(6, 30U);
        for (unsigned i = 0; i < expected[mode]; ++i) {
            tick(0, 0);
            request_is(399, 399);
        }
        tick(0, 0);
        request_is(-399, 399);
        ir_for(0, expected[mode] + 10U);
        request_is(-399, 399);
        assert(!straight_gap49.holding);
    }
}

static void check_interruption(void) {
    begin_mode(4);
    tick(4, 0);
    ir_for(6, 30U);
    tick(0, 0);
    request_is(399, 399);
    tick(2, 0);
    request_is(399, 270);
    tick(0, 0);
    request_is(399, -399);
    ir_for(6, 29U);
    tick(0, 0);
    request_is(399, -399);
    ir_for(6, 30U);
    tick(0, 0);
    request_is(399, 399);
    int before = finish_calls;
    tick(15, 0);
    request_is(0, 0);
    assert(!mock_running && finish_calls == before + 1);

    begin_mode(4);
    press_key2();
    assert(run_gap49_ms == 20U && selected_gap49 == 4U);
}

static void check_upper_priority(void) {
    begin_mode(4);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active);
    ir_for(6, 30U);
    tick(0, 0);
    request_is(399, 0);
    assert(upper_turn.active && !straight_gap49.holding);
    tick(15, 0);
    assert(upper_turn.blocked_stripe && mock_running);
    ir_for(0, 75U);
    request_is(399, -399);
    assert(!upper_turn.active && !straight_gap49.holding);
}

static void check_tick_wrap(void) {
    StraightGap49 gap = {.raw=UINT8_MAX};
    uint32_t at = UINT32_MAX - 14U;
    assert(!hold_straight49(&gap, 6, at, 4, false));
    assert(hold_straight49(&gap, 0, at + 30U, 4, false));
    assert(hold_straight49(&gap, 0, at + 33U, 4, false));
    assert(!hold_straight49(&gap, 0, at + 34U, 4, false));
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
    check_limits();
    check_interruption();
    check_upper_priority();
    check_tick_wrap();
    puts("49 gap durations, rearm, finish/upper priority, keys and 10ms reversal checks passed.");
#endif
    return 0;
}
