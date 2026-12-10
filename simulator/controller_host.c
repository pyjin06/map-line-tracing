#include "firmware.inc"

#ifdef _WIN32
#define SIM_EXPORT __declspec(dllexport)
#else
#define SIM_EXPORT __attribute__((visibility("default")))
#endif

typedef struct {
    int req_left, req_right, left12, left34, right12, right34;
    int finish, phase, u_stage, action, fault, invalid_pwm;
    int selected, finish_rule, run_mode, run_rule, led, page, last_phase;
    int upper_seen, upper_used, diag_fault, max_ratio, prolonged_loss, diag_finish;
} Sample;

static int last_run_input;

SIM_EXPORT void sim_start(int mode, unsigned profile, unsigned finish) {
    mock_sensors(6);
    host_init();
#if defined(FIELD33_HOST)
    selected_settings=(Settings33){(Mode33)mode,(CourseFinish)finish};
    (void)profile;
#elif defined(SAFE33_HOST)
    safe_selected_rule=finish;
    (void)mode; (void)profile;
#elif defined(COURSE_TRIAL_HOST)
    selected_settings = (CourseSettings){(CourseMode)mode, (uint8_t)profile, (CourseFinish)finish};
#elif defined(TRIAL_HOST)
    selected_settings = (TrialSettings){(TrialMode)mode, (uint8_t)profile, false, finish != 0};
#elif !defined(SIM_05)
    selected_mode = HOST_MODE;
    (void)mode; (void)profile; (void)finish;
#else
    (void)mode; (void)profile; (void)finish;
#endif
    mock_running = 1;
    last_run_input=1;
}

static int pwm(const TIM_HandleTypeDef *timer, unsigned forward, unsigned reverse, int *invalid) {
    int f = timer->compare[forward], r = timer->compare[reverse];
    if ((f && r) || f < 0 || r < 0 || f > PWM_MAX || r > PWM_MAX) *invalid = 1;
    return f - r;
}

/* The ABI exposes only a tick and four IR bits as live control inputs. */
static void step_input(uint32_t ms, unsigned ir, unsigned keys, Sample *out) {
    mock_tick = 1000U + ms;
    mock_sensors(ir);
    if (keys&1U) gpio_g.IDR &= ~GPIO_PIN_4;
    if (keys&2U) gpio_g.IDR &= ~GPIO_PIN_5;
    host_step();
    out->invalid_pwm = 0;
    out->req_left = requested_left;
    out->req_right = requested_right;
    out->left12 = pwm(&htim8, TIM_CHANNEL_2, TIM_CHANNEL_1, &out->invalid_pwm);
    out->left34 = pwm(&htim8, TIM_CHANNEL_4, TIM_CHANNEL_3, &out->invalid_pwm);
    out->right12 = pwm(&htim1, TIM_CHANNEL_1, TIM_CHANNEL_2, &out->invalid_pwm);
    out->right34 = pwm(&htim1, TIM_CHANNEL_3, TIM_CHANNEL_4, &out->invalid_pwm);
    out->finish = finish_calls;
    out->phase = -1;
    out->u_stage = out->action = out->fault = 0;
#if defined(COURSE_TRIAL_HOST)
    out->phase = course.phase;
    out->u_stage = course.u;
    out->action = course_action;
    out->fault = course.fault;
#elif defined(SIM_05) || defined(SAFE33_HOST)
    out->phase = course_phase;
#endif
    out->led=(int)(gpio_e.ODR&0x1CU);
#if defined(FIELD33_HOST)
    out->selected=selected_settings.mode;
    out->run_mode=run_settings.mode;
    out->finish_rule=selected_settings.finish;
    out->run_rule=run_settings.finish;
    out->page=panel.page;
#elif defined(SAFE33_HOST)
    out->finish_rule=(int)safe_selected_rule;
    out->run_rule=(int)safe_run_rule;
    out->page=safe_panel.page;
#endif
#if defined(FIELD33_HOST) || defined(SAFE33_HOST)
    out->last_phase=diag33.last_phase;
    out->upper_seen=diag33.upper_seen;
    out->upper_used=diag33.upper_used;
    out->diag_fault=diag33.fault;
    out->max_ratio=(int)diag_ratio33(&diag33);
    out->prolonged_loss=diag33.prolonged_loss;
    out->diag_finish=diag33.finish_called;
#endif
}

SIM_EXPORT void sim_step(uint32_t ms, unsigned ir, Sample *out) {
    step_input(ms, ir, 0, out);
}

SIM_EXPORT void sim_panel_step(uint32_t ms, unsigned ir, unsigned keys, int running, Sample *out) {
    if (last_run_input!=running) {
        last_run_input=running;
        mock_running=running;
    }
    step_input(ms, ir, keys, out);
}
