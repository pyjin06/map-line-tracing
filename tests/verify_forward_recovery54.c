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
    for (unsigned ms = 0; ms < 12U; ++ms) trace_tick(6);
    for (unsigned ms = 0; ms < 4U; ++ms) trace_tick(4);
    for (unsigned ms = 0; ms < 13U; ++ms) trace_tick(0);
    trace_tick(15);
    assert(finish_calls == 2);
}

#ifndef REFERENCE44
static void request_is(int left, int right) {
    assert(requested_left == left && requested_right == right);
}

static void output_is(int left, int right) {
    assert(written[0] == left && written[1] == left);
    assert(written[2] == right && written[3] == right);
}

static void begin54(void) {
    idle();
    selected_recovery54 = true;
    mock_running = 1;
}

static void check_duration(void) {
    for (int side = -1; side <= 1; side += 2) {
        bool left = side < 0;
        begin54();
        ir_for(6, 12U);
        ir_for(left ? 4U : 2U, 4U);
        request_is(left ? 270 : 399, left ? 399 : 270);
        for (unsigned i = 0; i < 12U; ++i) {
            tick(0, 0);
            request_is(left ? 0 : 399, left ? 399 : 0);
            output_is(left ? 0 : 399, left ? 399 : 0);
            assert(steering.losing && steering.last_side == side);
            assert(mock_tick - 1U - steering.lost_since == i);
        }
        for (unsigned i = 0; i < 5U; ++i) {
            tick(0, 0);
            request_is(left ? -399 : 399, left ? 399 : -399);
            output_is(left ? -399 : 399, left ? 399 : -399);
        }
        for (unsigned i = 0; i <= REVERSAL_OFF_MS; ++i) {
            tick(6, 0);
            request_is(399, 399);
            int inner = i < REVERSAL_OFF_MS ? 0 : 399;
            output_is(left ? inner : 399, left ? 399 : inner);
        }
    }
}

static void check_entry(void) {
    begin54();
    ir_for(6, 11U);
    ir_for(4, 4U);
    tick(0, 0);
    request_is(-399, 399);

    begin54();
    ir_for(6, 12U);
    ir_for(4, 3U);
    tick(0, 0);
    request_is(-399, 399);

    begin54();
    ir_for(6, 12U);
    ir_for(4, 6U);
    ir_for(2, 3U);
    tick(0, 0);
    request_is(399, -399);

    const uint8_t interrupts[] = {0, 5, 9, 10, 12, 14, 15};
    for (unsigned i = 0; i < sizeof(interrupts); ++i) {
        begin54();
        ir_for(6, 12U);
        ir_for(4, 4U);
        tick(interrupts[i], 0);
        ir_for(2, 4U);
        tick(0, 0);
        request_is(399, -399);
    }
}

static void check_cancel_and_rearm(void) {
    begin54();
    ir_for(6, 12U);
    ir_for(4, 4U);
    tick(0, 0);
    request_is(0, 399);
    tick(2, 0);
    request_is(399, 270);
    output_is(399, 270);
    ir_for(2, 4U);
    tick(0, 0);
    request_is(399, -399);

    ir_for(6, 11U);
    ir_for(4, 4U);
    tick(0, 0);
    request_is(-399, 399);

    ir_for(6, 12U);
    ir_for(2, 4U);
    tick(0, 0);
    request_is(399, 0);

    begin54();
    ir_for(2, 4U);
    tick(0, 0);
    request_is(399, -399);
}

static void check_upper_and_finish(void) {
    begin54();
    ir_for(6, 155U);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, FIRM_MS + 1U);
    assert(upper_turn.active);
    ir_for(6, 12U);
    ir_for(4, 4U);
    tick(0, 0);
    assert(upper_turn.active && !recovery54.armed && !recovery54.side);
    request_is(399, 0);

    int finishes = finish_calls;
    ir_for(15, TURN44_MAX_MS + 1U);
    assert(!upper_turn.active && upper_turn.blocked_stripe && finish_calls == finishes);
    tick(6, 0);
    tick(15, 0);
    assert(finish_calls == finishes + 1);
    output_is(0, 0);

    begin54();
    ir_for(6, 155U);
    ir_for(4, 4U);
    tick(0, 0);
    request_is(0, 399);
    tick(15, 0);
    assert(finish_calls == finishes + 2);
    output_is(0, 0);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1U);
    ir_for(6, 50U);
}

static void check_keys(void) {
    idle();
    assert(!selected_recovery54);
    press_key2();
    assert(selected_recovery54);
    press_key2();
    assert(!selected_recovery54);
    press_key2();
    mock_running = 1;
    press_key2();
    assert(run_recovery54 && selected_recovery54);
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
    check_duration();
    check_entry();
    check_cancel_and_rearm();
    check_upper_and_finish();
    puts("54: left/right, exact entry/expiry, continuous steering history, cancel/rearm, upper/finish and 10ms guard passed.");
#endif
    return 0;
}
