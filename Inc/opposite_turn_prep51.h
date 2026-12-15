#ifndef OPPOSITE_TURN_PREP51_H
#define OPPOSITE_TURN_PREP51_H

#include "course_control.h"

enum { PREP51_LEFT_MAX_AGE_MS = LOST_EVIDENCE_MS };
static const uint8_t prep_limits51[] = {0U, 8U, 16U, 24U};
enum { MODE51_COUNT = sizeof(prep_limits51) / sizeof(prep_limits51[0]) };

typedef enum { PREP51_WAIT_ENTRY, PREP51_WATCH, PREP51_HOLD, PREP51_USED } PrepStage51;

typedef struct {
    uint32_t left_at, weak_at, started_at;
    PrepStage51 stage;
    bool left_seen, weak_right;
} OppositePrep51;

static inline bool opposite_prep51(OppositePrep51 *s, const Course *c,
                                   CoursePhase before, UStage before_u,
                                   uint8_t raw, uint32_t now, uint8_t limit,
                                   bool upper_hold) {
    if (s->stage == PREP51_USED) return false;
    if (c->fault != COURSE_OK || upper_hold) {
        s->stage = PREP51_USED;
        return false;
    }

    CourseCue cue = course_cue(raw);
    if (s->stage == PREP51_WAIT_ENTRY) {
        /* BOTTOM_LEFTS spans two left bends, so that label cannot qualify. */
        if (before != MID_STRAIGHT || c->phase != UPPER_ENTRY || cue != FIRM_LEFT)
            return false;
        s->stage = PREP51_WATCH;
    }
    if (c->phase != UPPER_ENTRY || cue == FIRM_RIGHT) {
        s->stage = PREP51_USED;
        return false;
    }

    if (s->stage == PREP51_HOLD) {
        if (raw == 6U && now - s->started_at < limit) return true;
        s->stage = PREP51_USED;
        return false;
    }

    if (cue == FIRM_LEFT && now - c->cue_at >= FIRM_MS) {
        s->left_seen = true;
        s->left_at = now;
    }
    bool recent_left = s->left_seen && now - s->left_at <= PREP51_LEFT_MAX_AGE_MS;
    if (raw == 2U && recent_left) {
        if (!s->weak_right) s->weak_at = now;
        s->weak_right = true;
        return false;
    }

    /* course_update clears U_ENTRY on center, so use the prior sample's stage. */
    bool ready = raw == 6U && recent_left && s->weak_right &&
                 before_u == U_ENTRY && now - s->weak_at >= ENTRY_MS;
    s->weak_right = false;
    if (ready && limit) {
        s->stage = PREP51_HOLD;
        s->started_at = now;
        return true;
    }
    if (raw != 6U && raw != 4U && cue != FIRM_LEFT) s->left_seen = false;
    return false;
}

#endif
