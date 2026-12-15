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
static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 50);
}

static void wheel_is(int lf, int lr, int rf, int rr) {
    assert(written[LEFT_FRONT48] == lf && written[LEFT_REAR48] == lr);
    assert(written[RIGHT_FRONT48] == rf && written[RIGHT_REAR48] == rr);
}

static void begin_mode(unsigned mode) {
    idle();
    selected_wheel48 = (uint8_t)mode;
    mock_running = 1;
    ir_for(6, 155);
    assert(run_wheel48 == mode);
}

static void check_panel(void) {
    idle();
    assert(selected_wheel48 == 0U);
    for (unsigned i = 1; i < MODE48_COUNT; ++i) {
        press(1, 100);
        assert(selected_wheel48 == i);
    }
    press(1, 100);
    assert(selected_wheel48 == 0U);
    press(2, 850);
    assert(selected_settings.finish == FINISH_22);
    begin_mode(2);
    press(1, 100);
    assert(run_wheel48 == 2U && selected_wheel48 == 2U);
}

static void check_profiles(void) {
    static const int profile[][2] = {{-399,0},{0,-399},{-399,-200},{-200,-399},{-399,100},{100,-399}};
    for (unsigned i = 0; i < sizeof(profile) / sizeof(profile[0]); ++i) {
        begin_mode(i + 1U);
        ir_for(12, 16);
        wheel_is(profile[i][0], profile[i][1], 399, 399);
        ir_for(6, 12);
        wheel_is(399, 399, 399, 399);
        ir_for(3, 16);
        wheel_is(399, 399, profile[i][0], profile[i][1]);
    }
}

static void check_sign_changes(void) {
    begin_mode(5);
    tick(12, 0);
    wheel_is(0, 100, 399, 399);
    ir_for(12, 9);
    wheel_is(0, 100, 399, 399);
    tick(12, 0);
    wheel_is(-399, 100, 399, 399);
    tick(4, 0);
    wheel_is(0, 270, 399, 399);
    ir_for(4, 9);
    wheel_is(0, 270, 399, 399);
    tick(4, 0);
    wheel_is(270, 270, 399, 399);
}

static void check_upper_and_fallback(void) {
    begin_mode(5);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, 12);
    assert(course.phase == UPPER_ENTRY);
    wheel_is(399, 399, -399, -399);
    tick(3, 0);
    assert(upper_turn.active);
    wheel_is(399, 399, -399, -399);
    int before = finish_calls;
    tick(15, 0);
    wheel_is(399, 399, 0, 0);
    assert(upper_turn.blocked_stripe && finish_calls == before);
    course_fallback(&course, COURSE_NO_LINE, mock_tick);
    ir_for(8, 12);
    wheel_is(-399, -399, 399, 399);

    begin_mode(5);
    ir_for(14, 12);
    wheel_is(-399, -399, 399, 399);
    ir_for(0, 12);
    wheel_is(-399, -399, 399, 399);
}

static void check_wheel_probes(void) {
    idle();
    press(3, 1550);
    assert(meter37.state == M37_MENU);
    for (unsigned i = 0; i < 5U; ++i) press(1, 70);
    for (unsigned wheel = 0; wheel < MOTOR48_COUNT; ++wheel) {
        assert(meter37.profile == wheel + 5U);
        press(2, 70);
        assert(meter37.state == M37_TEST);
        while (mock_tick - meter37.started < M37_PRE) tick(6, 0);
        wheel_is(0, 0, 0, 0);
        tick(6, 0);
        for (unsigned i = 0; i < MOTOR48_COUNT; ++i)
            assert(written[i] == (i == wheel ? PROBE48_PWM : 0));
        if (wheel == 0U) tick(6, 1);
        else ir_for(6, PROBE48_MS + M37_COAST);
        wheel_is(0, 0, 0, 0);
        assert(meter37.state == M37_MENU);
        ir_for(6, 50);
        press(1, 70);
    }
    press(3, 100);
    assert(!meter37.state);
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
    check_panel();
    check_profiles();
    check_sign_changes();
    check_upper_and_fallback();
    check_wheel_probes();
    puts("48 modes, mirrored per-wheel PWM, 10ms protection, upper hold and wheel probes passed.");
#endif
    return 0;
}
