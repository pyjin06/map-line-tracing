#include <assert.h>
#include "mock_hal.h"

static int requested[4], applied[4];

static void capture_requests56(int m1, int m2, int m3, int m4) {
    requested[0] = m1;
    requested[1] = m2;
    requested[2] = m3;
    requested[3] = m4;
}

#include "firmware.inc"

typedef struct {
    int sign;
    uint32_t zero_at;
    bool powered;
} GuardCheck;

static GuardCheck guard[4];

static int read_pwm(const TIM_HandleTypeDef *timer, unsigned forward, unsigned reverse) {
    int f = timer->compare[forward], r = timer->compare[reverse];
    assert(f >= 0 && f <= 399 && r >= 0 && r <= 399 && !(f && r));
    return f - r;
}

static void check_outputs(void) {
    applied[0] = read_pwm(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1);
    applied[1] = read_pwm(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3);
    applied[2] = read_pwm(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2);
    applied[3] = read_pwm(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4);
    for (unsigned i = 0; i < 4; ++i) {
        GuardCheck *s = &guard[i];
        int pwm = applied[i];
        if (pwm) {
            int sign = pwm < 0 ? -1 : 1;
            if (s->sign && s->sign != sign) assert(!s->powered && mock_tick - s->zero_at >= 10U);
            s->sign = sign;
            s->powered = true;
        } else if (s->powered) {
            s->powered = false;
            s->zero_at = mock_tick;
        }
    }
}

static void tick(uint8_t raw, unsigned keys) {
    mock_sensors(raw);
    if (keys & 1U) gpio_g.IDR &= ~GPIO_PIN_4;
    if (keys & 2U) gpio_g.IDR &= ~GPIO_PIN_5;
    host_step();
    check_outputs();
    ++mock_tick;
}

static void ir_for(uint8_t raw, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(raw, 0);
}

static void idle(void) {
    mock_running = 0;
    ir_for(6, 55);
}

static void begin(unsigned mode, bool delay) {
    idle();
#if defined(REFERENCE_44)
    (void)mode;
    (void)delay;
    selected_turn44 = true;
#elif defined(REFERENCE_48)
    (void)delay;
    selected_wheel48 = (uint8_t)mode;
#elif defined(REFERENCE_50)
    (void)delay;
    selected_impulse50 = (uint8_t)mode;
#elif defined(REFERENCE_53)
    (void)delay;
    selected_exit53 = mode != 0;
#else
    panel.mode = (uint8_t)mode;
    panel.delayed_finish = delay;
#endif
    mock_running = 1;
}

static unsigned shortcut_stage(void) {
#ifdef U_SHORTCUT47_H
    return (unsigned)shortcut47.stage;
#else
    return 0;
#endif
}

static void trace_for(uint8_t raw, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) {
        tick(raw, 0);
        printf("%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%u\n",
               requested[0], requested[1], requested[2], requested[3],
               applied[0], applied[1], applied[2], applied[3], finish_calls, mock_running,
               course.phase, (unsigned)course.fault, upper_turn.active, upper_turn.blocked_stripe,
               shortcut_stage());
    }
}

static void prepare_lower(void) {
    course_phase(&course, BOTTOM_LEFTS, mock_tick);
    course.cue = FIRM_RIGHT;
    course.cue_at = mock_tick - FIRM_MS;
}

static void parity(unsigned mode) {
    const uint8_t course_ir[] = {6, 12, 3, 6, 12, 6, 12, 3, 6, 15, 2, 6, 12, 6, 15};
    const uint16_t course_ms[] = {170, 16, 18, 18, 15, 40, 16, 16, 15, 8, 6, 28, 16, 60, 3};
    begin(mode, false);
    for (unsigned i = 0; i < sizeof(course_ir); ++i) trace_for(course_ir[i], course_ms[i]);

    begin(mode, false);
    trace_for(15, 32);
    for (uint8_t raw = 0; raw < 15U; ++raw) trace_for(raw, 12);
    trace_for(15, 1);

    // Both strong directions; central and weak following inputs exercise 46, 50 and 53.
    begin(mode, false);
    trace_for(6, 155);
    trace_for(12, 45);
    trace_for(6, 25);
    trace_for(3, 45);
    trace_for(2, 8);
    trace_for(6, 25);
    trace_for(15, 1);

    // Successful lower reacquisition, then a separate failed attempt.
    begin(mode, false);
    trace_for(6, 155);
    prepare_lower();
    trace_for(3, 41);
    trace_for(6, 20);
    trace_for(0, 5);
    trace_for(3, 2);
    trace_for(2, 2);
    trace_for(6, 9);
    trace_for(15, 1);
    begin(mode, false);
    trace_for(6, 155);
    prepare_lower();
    trace_for(3, 41);
    trace_for(0, 170);
    trace_for(6, 20);
    trace_for(15, 4);
}

#ifdef TEST_56
static void outputs(int m1, int m2, int m3, int m4) {
    if (applied[0] != m1 || applied[1] != m2 || applied[2] != m3 || applied[3] != m4)
        fprintf(stderr, "Tick %lu mode %u: expected %d/%d/%d/%d, applied %d/%d/%d/%d\n",
                (unsigned long)mock_tick, (unsigned)run_mode56, m1, m2, m3, m4,
                applied[0], applied[1], applied[2], applied[3]);
    assert(applied[0] == m1 && applied[1] == m2 && applied[2] == m3 && applied[3] == m4);
}

static void press(unsigned key, unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) tick(6, key);
    ir_for(6, 55);
}

static void check_panel_and_probes(void) {
    assert(panel.mode == 0 && panel.delayed_finish && MODE56_COUNT == 7);
    idle();
    for (unsigned i = 1; i <= MODE56_COUNT; ++i) {
        press(1, 100);
        assert(panel.mode == i % MODE56_COUNT);
        uint32_t pulse = panel.keys.epoch + 1000U;
        for (unsigned n = 0; n < panel.mode; ++n)
            assert(panel_led45(&panel, &diag33, pulse + n*260U) == LED_WHITE);
        assert(panel_led45(&panel, &diag33, pulse + panel.mode*260U) == 0);
    }
    press(1, 800);
    assert(panel.mode == MODE56_EXIT);
    press(2, 800);
    assert(!panel.delayed_finish);
    press(2, 800);
    assert(panel.delayed_finish);

    press(3, 800);
    assert(!meter37.state && panel.mode == MODE56_EXIT && panel.delayed_finish);
    press(3, 1550);
    assert(meter37.state == M37_MENU && panel.mode == MODE56_EXIT && panel.delayed_finish);
    for (unsigned i = 0; i < 5U; ++i) press(1, 70);
    for (unsigned wheel = 0; wheel < 4; ++wheel) {
        assert(meter37.profile == wheel + 5U);
        press(2, 70);
        assert(meter37.state == M37_TEST);
        while (mock_tick - meter37.started < M37_PRE) tick(6, 0);
        outputs(0, 0, 0, 0);
        tick(6, 0);
        for (unsigned i = 0; i < 4; ++i) assert(applied[i] == (i == wheel ? 160 : 0));
        if (!wheel) {
            tick(6, 1);
        } else {
            ir_for(6, PROBE48_MS - 1U);
            assert(applied[wheel] == 160);
            tick(6, 0);
            outputs(0, 0, 0, 0);
            ir_for(6, M37_COAST);
        }
        outputs(0, 0, 0, 0);
        assert(meter37.state == M37_MENU);
        ir_for(6, 55);
        press(1, 70);
    }
    press(3, 100);
    assert(!meter37.state && panel.mode == MODE56_EXIT && panel.delayed_finish);
    mock_running = 1;
    press(1, 100);
    press(2, 800);
    assert(panel.mode == MODE56_EXIT && panel.delayed_finish && run_mode56 == MODE56_EXIT);
}

static void direct_wheels(int m1, int m2, int m3, int m4) {
    drive_outputs56((WheelDrive48){.pwm={m1,m2,m3,m4}}, true, EXIT53_NO_RACE_IR);
    check_outputs();
    ++mock_tick;
}

static void check_independent_guards(void) {
    idle();
    direct_wheels(160, -200, 399, 399);
    outputs(160, -200, 399, 399);
    for (unsigned i = 0; i < 10U; ++i) {
        direct_wheels(-399, -200, 399, 399);
        outputs(0, -200, 399, 399);
    }
    direct_wheels(-399, -200, 399, 399);
    outputs(-399, -200, 399, 399);
    direct_wheels(399, -200, 399, 399);
    outputs(0, -200, 399, 399);
    for (unsigned i = 0; i < 9U; ++i) {
        direct_wheels(399, -200, 399, 399);
        outputs(0, -200, 399, 399);
    }
    direct_wheels(399, -200, 399, 399);
    outputs(399, -200, 399, 399);
}

static void enter_shortcut(void) {
    begin(MODE56_SHORTCUT, false);
    ir_for(6, 155);
    prepare_lower();
    ir_for(3, 10);
    assert(shortcut47.stage == U47_PIVOT && shortcut47.reverse_ms == 0);
    outputs(399, 399, 0, 0);
    tick(3, 0);
    outputs(399, 399, -399, -399);
    ir_for(3, 30);
    assert(shortcut47.stage == U47_ARC && shortcut47.reverse_ms == 30U);
    assert(requested[2] == 150 && requested[3] == 150);
}

static void check_shortcut(void) {
    enter_shortcut();
    ir_for(6, 20);
    ir_for(0, 5);
    ir_for(3, 2);
    ir_for(2, 2);
    assert(shortcut47.stage == U47_REACQUIRE && shortcut47.evidence == U47_INNER);
    ir_for(6, 8);
    assert(shortcut47.stage == U47_REACQUIRE && requested[0] == 320);
    tick(6, 0);
    assert(shortcut47.stage == U47_TRACK && shortcut47.attempted && requested[0] == 399);

    enter_shortcut();
    ir_for(0, 79);
    assert(shortcut47.stage == U47_ARC);
    tick(0, 0);
    assert(shortcut47.stage == U47_RECOVER && requested[2] == -399);
    ir_for(0, RECOVER47_MAX_MS - 1U);
    assert(shortcut47.stage == U47_RECOVER);
    tick(0, 0);
    assert(shortcut47.stage == U47_STOP);
    outputs(0, 0, 0, 0);
    int finishes = finish_calls;
    tick(15, 0);
    assert(mock_running && finish_calls == finishes && shortcut47.blocked_stripe);
    outputs(0, 0, 0, 0);

    enter_shortcut();
    course_fallback(&course, COURSE_CONFLICT, mock_tick);
    tick(3, 0);
    assert(shortcut47.stage == U47_RECOVER);
    ir_for(6, 13);
    assert(shortcut47.stage == U47_TRACK && shortcut47.attempted);
    outputs(399, 399, 399, 399);
}

static void check_impulse_and_exit(void) {
    for (unsigned side = 0; side < 2; ++side) {
        uint8_t raw = side ? 3U : 12U;
        unsigned inner = side * 2U, outer = 2U - inner;
        begin(MODE56_IMPULSE, false);
        ir_for(6, 155);
        uint32_t at = mock_tick;
        for (unsigned n = 0; n < 10U; ++n) {
            tick(raw, 0);
            assert(!turn50.timing && applied[inner] == 0);
        }
        for (unsigned n = 0; n < 20U; ++n) {
            tick(raw, 0);
            assert(turn50.stage == TURN50_REVERSE && turn50.applied_at == at + 10U);
            assert(applied[inner] == -399 && applied[inner + 1U] == -399);
        }
        for (unsigned n = 0; n < 10U; ++n) {
            tick(raw, 0);
            assert(turn50.stage == TURN50_ZERO && turn50.applied_at == at + 30U);
            assert(applied[inner] == 0 && applied[inner + 1U] == 0 && applied[outer] == 399);
        }
        tick(raw, 0);
        assert(turn50.stage == TURN50_USED && applied[inner] == -399);

        begin(MODE56_EXIT, false);
        ir_for(6, 155);
        tick(raw, 0);
        assert(applied[inner] == 0 && !exit53.reverse_side);
        tick(6, 0);
        outputs(399, 399, 399, 399);
        ir_for(raw, 11);
        for (unsigned n = 0; n < 10U; ++n) {
            tick(6, 0);
            assert(requested[inner] == 399 && requested[outer] == 399 && exit53.damping);
            assert(applied[inner] == 0 && applied[inner + 1U] == 0);
            assert(applied[outer] == 200 && applied[outer + 1U] == 200);
        }
        tick(6, 0);
        outputs(399, 399, 399, 399);
        assert(!exit53.damping);
    }
    begin(MODE56_CYAN, true);
    tick(6, 0);
    assert(shortcut47.stage == U47_TRACK && !shortcut47.attempted &&
           turn50.stage == TURN50_READY && !turn50.timing && !exit53.reverse_side &&
           !line_state46.arc.side && !diag33.finish_called);
}

static int led_color(void) {
    return (int)(gpio_e.ODR & 0x1CU);
}

static void check_finish_and_led(void) {
    static const int colors[] = {
        LED_WHITE, LED_RED, LED_YELLOW, LED_GREEN, LED_GREEN, LED_BLUE,
        LED_PURPLE, LED_CYAN, LED_CYAN, 0
    };
    for (unsigned mode = 0; mode < MODE56_COUNT; ++mode) {
        begin(mode, true);
        tick(6, 0);
        assert(course.phase == DEPART && led_color() == LED_WHITE);
        for (unsigned p = DEPART; p <= SENSOR_ONLY; ++p) {
            course_phase(&course, (CoursePhase)p, mock_tick);
            tick(4, 0);
            assert(course.phase == (CoursePhase)p && led_color() == colors[p]);
        }
    }
    for (unsigned i = 0; i < 2; ++i) {
        begin(MODE56_CYAN, true);
        tick(6, 0);
        CoursePhase phase = i ? TOP_LEFTS : LOWER_EXIT;
        uint32_t at = mock_tick;
        course_phase(&course, phase, at);
        ir_for(4, 100);
        assert(led_color() == colors[phase]);
        ir_for(4, 100);
        assert(led_color() == 0);
        tick(4, 0);
        assert(led_color() == colors[phase]);
    }

    for (uint32_t edge = 6999U; edge <= 7001U; ++edge) {
        begin(MODE56_CYAN, true);
        tick(6, 0);
        mock_tick = run_started_at + 6998U;
        tick(6, 0);
        assert(course.phase == SENSOR_ONLY);
        mock_tick = run_started_at + edge;
        int finishes = finish_calls;
        tick(15, 0);
        assert(finish_calls == finishes + (edge >= 7000U));
        if (edge == 6999U) {
            ir_for(15, 4);
            assert(mock_running && finish_calls == finishes);
            tick(6, 0);
            tick(15, 0);
            assert(!mock_running && finish_calls == finishes + 1);
        }
    }
    idle();
    assert(panel.keys.page == 1 && led_color() == LED_BLUE);
    uint32_t slots = panel.keys.epoch + 650U;
    assert(panel_led45(&panel, &diag33, slots) == LED_GREEN);
    assert(panel_led45(&panel, &diag33, slots + 600U) == LED_RED);
    assert(panel_led45(&panel, &diag33, slots + 1200U) == LED_RED);
    assert(panel_led45(&panel, &diag33, slots + 1800U) == LED_GREEN);
}
#endif

int main(int argc, char **argv) {
    mock_sensors(6);
    host_init();
    if (argc > 1) {
        parity((unsigned)strtoul(argv[1], NULL, 10));
        return 0;
    }
#ifdef TEST_56
    check_panel_and_probes();
    check_independent_guards();
    check_shortcut();
    check_impulse_and_exit();
    check_finish_and_led();
    puts("56: controls/probes, per-wheel 10ms guards, shortcut reacquire/recovery/stop, applied impulse/exit, restart, LED and finish passed.");
#endif
    return 0;
}
