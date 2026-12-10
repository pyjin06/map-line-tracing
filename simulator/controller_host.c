#include "firmware.inc"

#ifdef _WIN32
#define SIM_EXPORT __declspec(dllexport)
#else
#define SIM_EXPORT __attribute__((visibility("default")))
#endif

typedef struct {
    int req_left, req_right, left12, left34, right12, right34;
    int finish, phase, u_stage, action, fault, invalid_pwm;
} Sample;

SIM_EXPORT void sim_start(int mode, unsigned profile, unsigned finish) {
    mock_sensors(6);
    host_init();
#if defined(COURSE_TRIAL_HOST)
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
}

static int pwm(const TIM_HandleTypeDef *timer, unsigned forward, unsigned reverse, int *invalid) {
    int f = timer->compare[forward], r = timer->compare[reverse];
    if ((f && r) || f < 0 || r < 0 || f > PWM_MAX || r > PWM_MAX) *invalid = 1;
    return f - r;
}

/* The ABI exposes only a tick and four IR bits as live control inputs. */
SIM_EXPORT void sim_step(uint32_t ms, unsigned ir, Sample *out) {
    mock_tick = 1000U + ms;
    mock_sensors(ir);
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
#elif defined(SIM_05)
    out->phase = course_phase;
#endif
}
