#ifndef FAST_DRIVE_H
#define FAST_DRIVE_H

#include "field_trial.h"

enum { PWM_MAX = 399, INNER_PWM = 270, FIRM_CORNER_TRIM = 14, REVERSAL_OFF_MS = 10 };

typedef struct {
    int legacy_applied;
    uint32_t legacy_ready, off_since;
    int8_t last_sign;
    bool powered;
} MotorSide;

/* Original 22 behavior, retained for the A comparison. */
static inline int legacy_safe_side(MotorSide *side, int target, uint32_t now) {
    if ((int32_t)(now - side->legacy_ready) < 0) return 0;
    if ((side->legacy_applied > 0 && target < 0) || (side->legacy_applied < 0 && target > 0)) {
        side->legacy_applied = 0;
        side->legacy_ready = now + REVERSAL_OFF_MS;
        return 0;
    }
    side->legacy_applied = target;
    return target;
}

static inline int motor_sign(int pwm) { return (pwm > 0) - (pwm < 0); }

static inline int protected_pwm(const MotorSide *side, int target, uint32_t now) {
    int sign = motor_sign(target);
    if (!sign || !side->last_sign || sign == side->last_sign) return target;
    return !side->powered && now - side->off_since >= REVERSAL_OFF_MS ? target : 0;
}

/* Observe applied polarity in every mode, including idle and A. Switching
 * profiles therefore cannot discard the last actual direction or off time. */
static inline void motor_observe(MotorSide *side, int applied, uint32_t now) {
    if (applied) {
        side->last_sign = motor_sign(applied);
        side->powered = true;
    } else if (side->powered) {
        side->powered = false;
        side->off_since = now;
    }
}

typedef struct {
    uint32_t lost_since, inner_since;
    int last_side;
    uint8_t last_inner;
    bool losing;
} FastSteering;

typedef struct { int left, right, side; } DriveCommand;

static inline DriveCommand fast_steering(FastSteering *state, const TrialSettings *settings,
                                         uint8_t raw, uint32_t now) {
    int side;
    switch (raw) {
    case 0U:
        if (!state->losing) {
            state->losing = true;
            state->lost_since = now;
        }
        side = state->last_side;
        if (!side && now - state->lost_since >= 8U) side = 1;
        break;
    case 8U: case 4U: case 12U: case 14U: case 13U:
        side = -1; break;
    case 1U: case 2U: case 3U: case 7U: case 11U:
        side = 1; break;
    case 5U:  side = state->last_side ? state->last_side : -1; break;
    case 10U: side = state->last_side ? state->last_side : 1; break;
    case 9U:  side = state->last_side; break;
    default:  side = 0; break;
    }
    if (raw) {
        state->losing = false;
        if (side) state->last_side = side;
    }

    int inner = -PWM_MAX;
    if ((raw == 2U || raw == 4U) && settings->mode >= TRIAL_BC) {
        static const uint8_t wait[TRIAL_MODE_COUNT] = {
            [TRIAL_BD2] = 2, [TRIAL_BD4] = 4, [TRIAL_BD6] = 6
        };
        if (raw != state->last_inner) state->inner_since = now;
        state->last_inner = raw;
        if (settings->mode == TRIAL_BC || now - state->inner_since < wait[settings->mode])
            inner = INNER_PWM;
    } else {
        state->last_inner = 0;
    }

    int forward = trial_forward_pwm(settings->speed_index);
    if (settings->corner_trim && (raw == 1U || raw == 3U || raw == 8U || raw == 12U))
        forward -= FIRM_CORNER_TRIM;
    if (side < 0) return (DriveCommand){inner, forward, side};
    if (side > 0) return (DriveCommand){forward, inner, side};
    return (DriveCommand){forward, forward, 0};
}

#endif
