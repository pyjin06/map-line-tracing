#ifndef TURN_IMPULSE50_H
#define TURN_IMPULSE50_H

#include "course_control.h"

enum { TURN50_REARM_CENTER_MS = 12U };

typedef struct { uint8_t reverse_ms, zero_ms; } ImpulseProfile50;
static const ImpulseProfile50 impulse_profiles50[] = {
    {0U, 0U}, {10U, 10U}, {20U, 10U}, {20U, 20U}, {30U, 20U}
};
enum { MODE50_COUNT = sizeof(impulse_profiles50) / sizeof(impulse_profiles50[0]) };

typedef enum { TURN50_READY, TURN50_REVERSE, TURN50_ZERO, TURN50_USED } TurnStage50;

typedef struct {
    uint32_t applied_at, center_at;
    TurnStage50 stage;
    uint8_t raw;
    int8_t side;
    bool timing, centering;
} TurnImpulse50;

/* Called with the post-guard PWM after the timer compare values have been written. */
static inline bool needs_clock50(const TurnImpulse50 *turn, int left, int right) {
    if (turn->timing) return false;
    int inner = turn->side < 0 ? left : right;
    return (turn->stage == TURN50_REVERSE && inner < 0) ||
           (turn->stage == TURN50_ZERO && inner == 0);
}

static inline DriveCommand impulse_command50(TurnImpulse50 *turn, const ImpulseProfile50 *profile,
                                             DriveCommand base, uint8_t raw, uint32_t now,
                                             bool upper_zone) {
    if (turn->centering && now - turn->center_at >= TURN50_REARM_CENTER_MS)
        turn->stage = TURN50_READY;
    if (raw == 6U && !turn->centering) turn->center_at = now;
    turn->centering = raw == 6U;

    if (turn->stage == TURN50_USED) return base;
    CourseCue cue = course_cue(raw);
    bool left = cue == FIRM_LEFT && base.left == -PWM_MAX && base.right == PWM_MAX;
    bool right = cue == FIRM_RIGHT && base.left == PWM_MAX && base.right == -PWM_MAX;
    if (upper_zone || (!left && !right)) {
        if (turn->stage != TURN50_READY || (upper_zone && (left || right)))
            turn->stage = TURN50_USED;
        return base;
    }

    if (turn->stage == TURN50_READY) {
        turn->stage = TURN50_REVERSE;
        turn->raw = raw;
        turn->side = left ? -1 : 1;
        turn->timing = false;
    } else if (raw != turn->raw) {
        turn->stage = TURN50_USED;
        return base;
    }

    if (turn->stage == TURN50_REVERSE && turn->timing &&
        now - turn->applied_at >= profile->reverse_ms) {
        turn->stage = TURN50_ZERO;
        turn->timing = false;
    }
    if (turn->stage == TURN50_ZERO) {
        if (!turn->timing || now - turn->applied_at < profile->zero_ms)
            return turn->side < 0 ? (DriveCommand){0, PWM_MAX, -1}
                                  : (DriveCommand){PWM_MAX, 0, 1};
        turn->stage = TURN50_USED;
    }
    return base;
}

#endif
