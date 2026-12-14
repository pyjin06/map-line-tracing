#ifndef UPPER_TURN44_H
#define UPPER_TURN44_H

#include "steering32.h"

enum {
    TURN44_MIN_MS = 40U, TURN44_MAX_MS = 120U,
    TURN44_CENTER_MS = 12U, TURN44_OPPOSITE_MS = 8U,
    TURN44_INNER = 0, TURN44_OUTER = 399
};

typedef struct {
    uint32_t since;
    bool active, blocked_stripe;
} UpperTurn44;

/* Run after observe32. Reuse the course observer's continuous cue timers
 * and its existing loss-of-evidence fallback, including prolonged 0000. */
static inline void update_turn44(UpperTurn44 *turn, CoursePhase before,
                                 const Course *c, uint8_t raw, uint32_t now,
                                 uint32_t min_ms) {
    if (c->fault != COURSE_OK || c->phase != UPPER_U) {
        turn->active = false;
    } else if (before == UPPER_ENTRY && course_cue(raw) == FIRM_RIGHT) {
        turn->since = now;
        turn->active = true;
    } else if (turn->active) {
        uint32_t elapsed = now - turn->since;
        uint32_t continuous = now - c->cue_at;
        if (elapsed >= TURN44_MAX_MS ||
            (c->cue == FIRM_LEFT && continuous >= TURN44_OPPOSITE_MS) ||
            (elapsed >= min_ms && c->cue == CENTER && continuous >= TURN44_CENTER_MS))
            turn->active = false;
    }

    /* Expiration cannot turn the same uninterrupted stripe into a finish. */
    if (raw != 15U) turn->blocked_stripe = false;
    else if (turn->active) turn->blocked_stripe = true;
}

static inline DriveCommand steer_turn44(DriveCommand bc, uint8_t raw) {
    CourseCue cue = course_cue(raw);
    if (cue == FIRM_RIGHT || cue == RIGHT_APPROACH) return bc;
    return drive32(1, TURN44_INNER, TURN44_OUTER);
}
#endif
