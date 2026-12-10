#ifndef COURSE_TRIAL_H
#define COURSE_TRIAL_H

#include "field_trial.h"

typedef enum { COURSE_BASE, MAP_DIR, MAP_SPEED, UPPER_U_ONLY, BOTH_U, MAP_COMBINED, COURSE_MODE_COUNT } CourseMode;
typedef enum { FINISH_22, FINISH_28, FINISH_COURSE, COURSE_FINISH_COUNT } CourseFinish;

typedef struct {
    CourseMode mode;
    uint8_t profile;
    CourseFinish finish;
} CourseSettings;

/* Reuse the 29 button debouncer and run lock. Its three action fields encode
 * the completed gestures, while 30 keeps its own independent settings. */
static inline void course_panel_update(TrialPanel *panel, CourseSettings *settings,
                                        uint32_t now, uint8_t keys) {
    TrialSettings action = {0};
    trial_update(panel, &action, now, keys);
    if (action.mode)
        settings->mode = (CourseMode)((settings->mode + 1) % COURSE_MODE_COUNT);
    if (action.speed_index) settings->profile = (settings->profile + 1U) % 3U;
    if (action.finish_guard)
        settings->finish = (CourseFinish)((settings->finish + 1) % COURSE_FINISH_COUNT);
}

static inline int course_panel_display(const TrialPanel *panel, const CourseSettings *settings,
                                        uint32_t now) {
    /* Same six colors, speed pulses and finish slot as 29. Purple represents
     * the experimental third finish rule. The former trim slot is dark. */
    uint32_t phase = (now - panel->display_since) % 3200U;
    if (phase >= 2000U && phase < 2200U && settings->finish == FINISH_COURSE) return LED_PURPLE;
    TrialSettings display = {.mode = (TrialMode)settings->mode, .speed_index = settings->profile,
                             .finish_guard = settings->finish == FINISH_28};
    return phase >= 2400U ? 0 : trial_display(panel, &display, now);
}

#endif
