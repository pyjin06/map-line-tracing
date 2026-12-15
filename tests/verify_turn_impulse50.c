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
static void begin_mode(unsigned mode) {
    idle();
    selected_impulse50 = (uint8_t)mode;
    mock_running = 1;
    ir_for(6, 155U);
    assert(run_impulse50 == &impulse_profiles50[mode]);
    assert(turn50.stage == TURN50_READY);
}

static void press_key2(void) {
    for (unsigned i = 0; i < 100U; ++i) tick(6, 1);
    ir_for(6, 50U);
}

static void check_panel(void) {
    assert(selected_impulse50 == 0U);
    idle();
    for (unsigned i = 1; i <= MODE50_COUNT; ++i) {
        press_key2();
        assert(selected_impulse50 == i % MODE50_COUNT);
    }
    begin_mode(2);
    press_key2();
    assert(selected_impulse50 == 2U && run_impulse50 == &impulse_profiles50[2]);
}

static void run_pulse(unsigned mode, bool left) {
    uint8_t raw = left ? 12U : 3U;
    static const uint8_t reverse[] = {0U, 10U, 20U, 20U, 30U};
    static const uint8_t zero[] = {0U, 10U, 10U, 20U, 20U};
    unsigned inner = left ? 0U : 2U;
    begin_mode(mode);
    uint32_t first = mock_tick;
    for (unsigned i = 0; i < 10U; ++i) {
        tick(raw, 0);
        assert(turn50.stage == TURN50_REVERSE && !turn50.timing);
        assert(written[inner] == 0 && written[2U-inner] == 399);
    }
    for (unsigned i = 0; i < reverse[mode]; ++i) {
        tick(raw, 0);
        assert(turn50.stage == TURN50_REVERSE && turn50.timing);
        assert(turn50.applied_at == first + 10U && written[inner] == -399);
    }
    for (unsigned i = 0; i < zero[mode]; ++i) {
        tick(raw, 0);
        assert(turn50.stage == TURN50_ZERO && turn50.timing);
        assert(turn50.applied_at == first + 10U + reverse[mode]);
        assert(written[inner] == 0 && written[2U-inner] == 399);
    }
    tick(raw, 0);
    assert(turn50.stage == TURN50_USED && written[inner] == -399);
    ir_for(raw, 60U);
    assert(turn50.stage == TURN50_USED && written[inner] == -399);
}

static void enter_zero(void) {
    begin_mode(1);
    ir_for(12, 21U);
    assert(turn50.stage == TURN50_ZERO && written[0] == 0);
}

static void check_sensor_change_and_rearm(void) {
    enter_zero();
    tick(8, 0); /* Same-direction pattern change restores the negative request immediately. */
    assert(turn50.stage == TURN50_USED && requested_left == -399 && written[0] == -399);
    ir_for(6, TURN50_REARM_CENTER_MS - 1U);
    ir_for(12, 25U);
    assert(turn50.stage == TURN50_USED && written[0] == -399);
    ir_for(6, TURN50_REARM_CENTER_MS);
    ir_for(12, 21U);
    assert(turn50.stage == TURN50_ZERO);

    enter_zero();
    tick(4, 0);
    assert(turn50.stage == TURN50_USED && requested_left == 270);
    assert(written[0] == 0); /* A genuine sign reversal still needs the full 10ms. */
    ir_for(4, 9U);
    assert(written[0] == 270);

    enter_zero();
    int before = finish_calls;
    tick(15, 0);
    assert(!mock_running && finish_calls == before + 1);
    assert(written[0] == 0 && written[2] == 0);
}

static void check_upper_priority(void) {
    begin_mode(1);
    course_phase(&course, UPPER_ENTRY, mock_tick);
    ir_for(3, 55U);
    assert(upper_turn.active && turn50.stage == TURN50_USED);
    assert(written[0] == 399 && written[2] == -399);
    int before = finish_calls;
    tick(15, 0);
    assert(upper_turn.blocked_stripe && mock_running && finish_calls == before);
    assert(written[0] == 399 && written[2] == 0);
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
    for (unsigned mode = 1; mode < MODE50_COUNT; ++mode) {
        run_pulse(mode, true);
        run_pulse(mode, false);
    }
    check_sensor_change_and_rearm();
    check_upper_priority();
    puts("50 actual-PWM timing, mirroring, one-shot, upper/finish priority and 10ms reversal checks passed.");
#endif
    return 0;
}
