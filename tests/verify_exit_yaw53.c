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
static void output_is(int left, int right) {
    if (written[0] != left || written[2] != right)
        fprintf(stderr, "Tick %lu: wanted %d/%d, applied %d/%d\n",
                (unsigned long)mock_tick - 1UL, left, right, written[0], written[2]);
    assert(written[0] == left && written[1] == left);
    assert(written[2] == right && written[3] == right);
    assert(applied_left34 == left && applied_right34 == right);
}

static void start_run53(void) {
    idle();
    selected_exit53 = true;
    mock_running = 1;
    ir_for(6, 155U);
    assert(run_exit53 && !exit53.reverse_side && finish_armed);
    output_is(399, 399);
}

static void strong_turn(bool left) {
    ir_for(left ? 12U : 3U, REVERSAL_OFF_MS + 1U);
    output_is(left ? -399 : 399, left ? 399 : -399);
}

static void check_center_release(void) {
    for (int turn = 0; turn < 2; ++turn) {
        bool left = turn == 0;
        start_run53();
        strong_turn(left);
        for (unsigned i = 0; i < REVERSAL_OFF_MS; ++i) {
            tick(6, 0);
            assert(requested_left == 399 && requested_right == 399 && exit53.damping);
            output_is(left ? 0 : 200, left ? 200 : 0);
        }
        tick(6, 0);
        output_is(399, 399);
        assert(!exit53.reverse_side && !exit53.damping);
    }
}

static void check_without_actual_strong_reverse(void) {
    start_run53();
    tick(12, 0);  /* Requested reverse is blocked by the prior forward output. */
    output_is(0, 399);
    tick(6, 0);
    output_is(399, 399);

    /* The fresh run has no remembered left cue from the blocked request. */
    start_run53();
    ir_for(0, 24U);
    output_is(399, -399);
    tick(6, 0);
    output_is(399, 0);
    assert(!exit53.damping);
}

static void check_existing_off_time(void) {
    start_run53();
    strong_turn(true);
    ir_for(4, 3U);  /* The weak +270 request already started the same guard. */
    output_is(0, 399);
    for (unsigned i = 3U; i < REVERSAL_OFF_MS; ++i) {
        tick(6, 0);
        output_is(0, 200);
    }
    tick(6, 0);
    output_is(399, 399);
}

static void check_interruption(void) {
    start_run53();
    strong_turn(true);
    tick(6, 0);
    output_is(0, 200);
    tick(4, 0);
    output_is(0, 399);
    tick(6, 0);
    output_is(0, 399);  /* Same guard, no second intervention. */
    assert(!exit53.damping);

    strong_turn(true);
    tick(6, 0);
    output_is(0, 200);  /* Fresh applied reverse can arm the next release. */
    int finishes = finish_calls;
    tick(15, 0);
    output_is(0, 0);
    assert(finish_calls == finishes + 1 && !mock_running && !exit53.reverse_side);

    start_run53();
    strong_turn(false);
    tick(6, 0);
    output_is(200, 0);
    mock_running = 0;
    tick(6, 0);
    output_is(0, 0);
    assert(!exit53.reverse_side && !exit53.damping);
}

static void check_upper_priority(void) {
    start_run53();
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active);
    output_is(399, -399);
    tick(6, 0);
    assert(upper_turn.active && !exit53.reverse_side);
    assert(requested_left == 399 && requested_right == 0);
    output_is(399, 0);
    int finishes = finish_calls;
    ir_for(15, TURN44_MAX_MS + 1U);
    assert(!upper_turn.active && upper_turn.blocked_stripe && finish_calls == finishes);
    tick(6, 0);
    tick(15, 0);
    assert(finish_calls == finishes + 1);
    output_is(0, 0);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1U);
    ir_for(6, 50U);
}

static void check_keys(void) {
    idle();
    assert(!selected_exit53);
    press_key2();
    assert(selected_exit53);
    press_key2();
    assert(!selected_exit53);
    press_key2();
    assert(selected_exit53);
    mock_running = 1;
    press_key2();
    assert(run_exit53 && selected_exit53);
    idle();
    press_key2();
    assert(!selected_exit53);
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
    check_keys();
    check_center_release();
    check_without_actual_strong_reverse();
    check_existing_off_time();
    check_interruption();
    check_upper_priority();
    puts("53: both sides, applied reverse, remaining off time, cancellation, upper/finish and keys passed.");
#endif
    return 0;
}
