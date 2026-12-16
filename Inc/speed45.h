#ifndef SPEED45_H
#define SPEED45_H

#include "upper_turn44.h"

enum {
    PREPARE45_CENTER_MS = 8U,
    PREPARE45_OFF_MS = 12U,
    RELEASE45_FIRM_MS = 4U,
    RELEASE45_MAX_MS = 16U,
    STRAIGHT45_CENTER_MS = 80U,
    STRAIGHT45_TRIM_MS = 16U,
    STRAIGHT45_INNER_PWM = 370,
    FINISH45_ARM_MS = 150U,
    FINISH45_DELAY_MS = 7000U
};

enum {
    SPEED45_PREPARE = 1U,
    SPEED45_RELEASE = 2U,
    SPEED45_STRAIGHT = 4U
};

typedef struct {
    int16_t weak_pwm;                     /* Zero keeps the BC399 value. */
    int16_t left_reverse, right_reverse;  /* Zero keeps the BC399 value. */
    uint8_t upper_min_ms;                 /* Zero disables the upper hold. */
    uint8_t features;
} SpeedProfile45;

static const SpeedProfile45 speed_profiles45[] = {
    [0] = {.upper_min_ms = TURN44_MIN_MS},
    [1] = {0},
    [2] = {.upper_min_ms = TURN44_MIN_MS, .weak_pwm = 220},
    [3] = {.upper_min_ms = TURN44_MIN_MS, .weak_pwm = 320},
    [4] = {.upper_min_ms = TURN44_MIN_MS, .weak_pwm = 350},
    [5] = {.upper_min_ms = TURN44_MIN_MS, .left_reverse = -200, .right_reverse = -200},
    [6] = {.upper_min_ms = TURN44_MIN_MS, .left_reverse = -300, .right_reverse = -300},
    [7] = {.upper_min_ms = TURN44_MIN_MS, .left_reverse = -300},
    [8] = {.upper_min_ms = TURN44_MIN_MS, .right_reverse = -300},
    [9] = {.upper_min_ms = TURN44_MIN_MS, .features = SPEED45_PREPARE},
    [10] = {.upper_min_ms = TURN44_MIN_MS, .features = SPEED45_RELEASE},
    [11] = {.upper_min_ms = 20U},
    [12] = {.upper_min_ms = 60U},
    [13] = {.upper_min_ms = TURN44_MIN_MS, .features = SPEED45_STRAIGHT},
};
enum { SPEED45_COUNT = sizeof(speed_profiles45) / sizeof(speed_profiles45[0]) };

typedef struct {
    uint32_t since, previous_ms;
    uint8_t raw, previous;
} SpeedHistory45;

static inline bool changes_pwm45(const SpeedProfile45 *p) {
    return p->weak_pwm || p->left_reverse || p->right_reverse || p->features;
}

static inline void observe_speed45(SpeedHistory45 *h, uint8_t raw, uint32_t now) {
    if (h->raw == raw) return;
    h->previous = h->raw;
    h->previous_ms = now - h->since;
    h->raw = raw;
    h->since = now;
}

static inline bool straight_course45(const Course *c) {
    return c->fault == COURSE_OK &&
           (c->phase == DEPART || c->phase == MID_STRAIGHT || c->phase == HOME_STRAIGHT);
}

static inline DriveCommand shape_command45(const SpeedProfile45 *p, SpeedHistory45 *h,
                                            const Course *course, DriveCommand bc,
                                            uint8_t raw, uint32_t now) {
    if (p->features) observe_speed45(h, raw, now);
    if (raw == 2U || raw == 4U) {
        uint32_t age = now - h->since;
        if (h->previous == 6U) {
            if ((p->features & SPEED45_PREPARE) && h->previous_ms >= PREPARE45_CENTER_MS &&
                age < PREPARE45_OFF_MS)
                return drive32(bc.side, 0, PWM_MAX);
            if ((p->features & SPEED45_STRAIGHT) && h->previous_ms >= STRAIGHT45_CENTER_MS &&
                age < STRAIGHT45_TRIM_MS && straight_course45(course))
                return drive32(bc.side, STRAIGHT45_INNER_PWM, PWM_MAX);
        }
        return p->weak_pwm ? drive32(bc.side, p->weak_pwm, PWM_MAX) : bc;
    }

    /* Only one-sided strong patterns get the experimental reverse limits.
     * Keep lost-line and split-pattern recovery on the BC399 rule. */
    CourseCue cue = course_cue(raw);
    bool wide_left = raw == 14U, wide_right = raw == 7U;
    int reverse;
    if (cue == FIRM_LEFT || wide_left) reverse = p->left_reverse;
    else if (cue == FIRM_RIGHT || wide_right) reverse = p->right_reverse;
    else return bc;

    if ((p->features & SPEED45_RELEASE) && (wide_left || wide_right) &&
        h->previous_ms >= RELEASE45_FIRM_MS && now - h->since < RELEASE45_MAX_MS &&
        course_cue(h->previous) == (wide_left ? FIRM_LEFT : FIRM_RIGHT))
        return drive32(bc.side, p->weak_pwm ? p->weak_pwm : INNER_PWM, PWM_MAX);

    return reverse ? drive32(bc.side, reverse, PWM_MAX) : bc;
}

static inline bool finish_ready45(bool *armed, uint32_t elapsed, uint16_t earliest, uint8_t raw) {
    if (raw != 15U) {
        if (elapsed >= FINISH45_ARM_MS) *armed = true;
    } else if (elapsed < earliest) {
        *armed = false; /* An early stripe must clear before a fresh hit. */
    }
    return *armed && elapsed >= earliest;
}

#endif
