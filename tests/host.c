/* This include is generated from the selected Git commit. */
#include <string.h>
#include "firmware.inc"

static int signed_pwm(const TIM_HandleTypeDef *timer, unsigned forward, unsigned reverse) {
    int f = timer->compare[forward], r = timer->compare[reverse];
    if ((f && r) || f < 0 || r < 0 || f > PWM_MAX || r > PWM_MAX) {
        fprintf(stderr, "Invalid H-bridge outputs at tick %u: %d %d\n", mock_tick, f, r);
        exit(EXIT_FAILURE);
    }
    return f - r;
}

int main(int argc, char **argv) {
    char line[160];
    int direct = argc == 2 && strcmp(argv[1], "--drive") == 0;
    unsigned ms = 0;
    mock_sensors(6);
    host_init();
#ifdef TRIAL_HOST
    int scripted_panel = 0;
    unsigned last_run_input = 0;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--drive")) direct = 1;
        else if (!strcmp(argv[i], "--panel")) scripted_panel = 1;
        else if (!strcmp(argv[i], "--settings") && i + 1 < argc) {
            unsigned mode, speed, trim, guard;
            char extra;
            if (sscanf(argv[++i], "%u,%u,%u,%u%c", &mode, &speed, &trim, &guard, &extra) != 4) return 2;
#ifdef COURSE_TRIAL_HOST
            if (mode >= COURSE_MODE_COUNT || speed >= 3 || trim || guard >= COURSE_FINISH_COUNT) return 2;
            selected_settings = (CourseSettings){(CourseMode)mode, (uint8_t)speed, (CourseFinish)guard};
#else
            if (
                mode >= TRIAL_MODE_COUNT || speed >= TRIAL_SPEED_COUNT || trim > 1 || guard > 1)
                return 2;
            selected_settings = (TrialSettings){(TrialMode)mode, (uint8_t)speed, trim != 0, guard != 0};
#endif
        } else return 2;
    }
    if (direct && scripted_panel) return 2;
    run_settings = selected_settings;
    mock_running = !direct && !scripted_panel;
#else
    selected_mode = HOST_MODE;
    mock_running = !direct;
#endif
    fputs("ms,ir,enc2,enc3,enc4,enc5,req_l,req_r,left12,left34,right12,right34,drive_calls,finish_calls", stdout);
#ifdef COURSE_TRIAL_HOST
    fputs(",mode,profile,finish_rule,run_mode,run_profile,run_finish_rule,led,phase,u_stage,confidence,fault,action",
          stdout);
#elif defined(TRIAL_HOST)
    fputs(",mode,speed_pwm,trim,guard,run_mode,run_speed_pwm,run_trim,run_guard,led", stdout);
#endif
    putchar('\n');

    while (fgets(line, sizeof line, stdin)) {
        unsigned raw = 6, enc2 = 0, enc3 = 0, enc4 = 0, enc5 = 0;
        int left, right;
        char extra;
        mock_tick = 1000U + ms;
        drive_calls = 0;
        if (direct) {
            if (sscanf(line, "%d %d %c", &left, &right, &extra) != 2) return 2;
            drive(left, right);
        } else {
            unsigned keys = 0;
#ifdef TRIAL_HOST
            if (scripted_panel) {
                unsigned run_input;
                int count = sscanf(line, "%u %u %u %u %u %u %u %c",
                                   &raw, &enc2, &enc3, &enc4, &enc5, &run_input, &keys, &extra);
                if (count != 7 || run_input > 1 || keys > 3) return 2;
                if (run_input != last_run_input) {
                    mock_running = (int)run_input;
                    last_run_input = run_input;
                }
            } else
#endif
            if (sscanf(line, "%u %u %u %u %u %c", &raw, &enc2, &enc3, &enc4, &enc5, &extra) != 5)
                return 2;
            if (raw > 15U || enc2 > UINT16_MAX || enc3 > UINT16_MAX ||
                enc4 > UINT16_MAX || enc5 > UINT16_MAX) return 2;
            mock_sensors(raw);
            if (keys & 1U) GPIOG->IDR &= ~GPIO_PIN_4;
            if (keys & 2U) GPIOG->IDR &= ~GPIO_PIN_5;
            htim2.counter = (uint16_t)enc2;
            htim3.counter = (uint16_t)enc3;
            htim4.counter = (uint16_t)enc4;
            htim5.counter = (uint16_t)enc5;
            host_step();
        }
        printf("%u,%u,%u,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d",
               ms++, raw, enc2, enc3, enc4, enc5, requested_left, requested_right,
               signed_pwm(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1),
               signed_pwm(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3),
               signed_pwm(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2),
               signed_pwm(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4), drive_calls, finish_calls);
#ifdef COURSE_TRIAL_HOST
        printf(",%d,%u,%d,%d,%u,%d,%u,%d,%d,%u,%d,%u",
               selected_settings.mode, selected_settings.profile, selected_settings.finish,
               run_settings.mode, run_settings.profile, run_settings.finish,
               (unsigned)(GPIOE->ODR & 0x1CU), course.phase, course.u, course_confidence(&course),
               course.fault, course_action);
#elif defined(TRIAL_HOST)
        printf(",%d,%d,%d,%d,%d,%d,%d,%d,%u",
               selected_settings.mode, trial_forward_pwm(selected_settings.speed_index),
               selected_settings.corner_trim, selected_settings.finish_guard, run_settings.mode,
               trial_forward_pwm(run_settings.speed_index), run_settings.corner_trim,
               run_settings.finish_guard, (unsigned)(GPIOE->ODR & 0x1CU));
#endif
        putchar('\n');
    }
    return ferror(stdin) ? EXIT_FAILURE : EXIT_SUCCESS;
}
