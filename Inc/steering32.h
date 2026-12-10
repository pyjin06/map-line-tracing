#ifndef STEERING32_H
#define STEERING32_H

#include "course_control.h"

typedef struct {
    int strategy; /* 0: B+C, 1: fixed tiers, 2: trend and hold */
    int cap, inner, middle, edge, confirm_ms;
    int course_evidence;
    int old_straight, old_curve;
} Tuning32;

typedef struct {
    uint32_t evidence_at, seen_at, lost_at;
    int evidence_side, last_side;
    uint8_t previous_kind;
    bool lost, growing;
} Steering32;

typedef enum { CENTER32, INNER32, PAIR32, EDGE32, WIDE32, LOST32, SPLIT32 } Kind32;
typedef struct { Kind32 kind; int side; } Reading32;

static inline Reading32 reading32(uint8_t raw) {
    /* 1101/1011 have a pair plus an isolated hit. Treat that as ambiguous. */
    static const Reading32 readings[16] = {
        {LOST32, 0}, {EDGE32, 1}, {INNER32, 1}, {PAIR32, 1},
        {INNER32, -1}, {SPLIT32, -1}, {CENTER32, 0}, {WIDE32, 1},
        {EDGE32, -1}, {SPLIT32, 0}, {SPLIT32, 1}, {SPLIT32, 1},
        {PAIR32, -1}, {SPLIT32, -1}, {WIDE32, -1}, {CENTER32, 0},
    };
    return readings[raw & 15U];
}

static inline DriveCommand drive32(int side, int inner, int outer) {
    if (side < 0) return (DriveCommand){inner, outer, side};
    if (side > 0) return (DriveCommand){outer, inner, side};
    return (DriveCommand){outer, outer, 0};
}

static inline DriveCommand cap32(DriveCommand result, int cap) {
    if (result.left > cap) result.left = cap;
    if (result.right > cap) result.right = cap;
    return result;
}

static inline DriveCommand steer32(Steering32 *state, FastSteering *original,
                                    const Tuning32 *p, uint8_t raw, uint32_t now) {
    if (p->strategy == 0) {
        static const TrialSettings bc = {.mode = TRIAL_BC};
        DriveCommand command = fast_steering(original, &bc, raw, now);
        if (raw == 2U || raw == 4U) return drive32(command.side, p->inner, p->cap);
        return cap32(command, p->cap);
    }

    Reading32 r = reading32(raw);
    if (r.kind == CENTER32) {
        state->evidence_side = 0;
        state->previous_kind = CENTER32;
        state->lost = false;
        return drive32(0, 0, p->cap);
    }
    bool recent = state->last_side && now - state->seen_at <= 75U;
    if (r.kind == LOST32 || r.kind == SPLIT32) {
        state->evidence_side = 0;
        state->previous_kind = r.kind;
        int cruise = p->cap * 3 / 4;
        if (r.kind == SPLIT32) {
            state->lost = false;
            return drive32(recent ? state->last_side : r.side, cruise / 2, cruise);
        }
        if (!state->lost) {
            state->lost = true;
            state->lost_at = now;
        }
        uint32_t missing = now - state->lost_at;
        if (missing >= 180U) return drive32(0, 0, 0);
        return drive32(recent ? state->last_side : 0, missing < 14U ? 0 : -180, cruise);
    }

    bool hard = r.kind == EDGE32 || r.kind == PAIR32;
    bool grew = hard && state->previous_kind == INNER32 && r.side == state->last_side;
    if (!hard || r.side != state->evidence_side) {
        state->evidence_at = now;
        state->evidence_side = hard ? r.side : 0;
        state->growing = grew;
    }
    state->last_side = r.side;
    state->seen_at = now;
    state->previous_kind = r.kind;
    state->lost = false;
    int inner = p->inner;
    if (r.kind == WIDE32) inner = (p->inner + 100) / 2;
    if (r.kind == PAIR32) inner = p->middle;
    if (r.kind == EDGE32) inner = p->edge;
    uint32_t wait = (uint32_t)p->confirm_ms / (state->growing ? 2U : 1U);
    if (p->strategy == 2 && hard && now - state->evidence_at < wait)
        inner = p->middle > 0 ? p->middle : 0;
    return drive32(r.side, inner, p->cap);
}

typedef struct {
    uint32_t left_at, right_at;
    bool saw_inner_left, right_active;
} CourseEvidence32;

/* A separate experiment only at DEPART. An isolated right correction may
 * persist on a straight. A left corner still requires a local left approach
 * followed by the original firm-IR confirmation. No position is available. */
static inline void observe32(Course *course, CourseEvidence32 *evidence,
                               const Tuning32 *p, uint8_t raw, uint32_t now) {
    if (p->course_evidence && course->phase == DEPART) {
        if (raw == 4U || raw == 14U) {
            evidence->saw_inner_left = true;
            evidence->left_at = now;
        } else if (raw == 1U || raw == 2U || raw == 3U || raw == 7U) {
            evidence->saw_inner_left = false;
        }
        if (raw == 1U || raw == 3U) {
            if (!evidence->right_active) evidence->right_at = now;
            evidence->right_active = true;
            if (now - evidence->right_at < 92U) raw = 2U;
        } else {
            evidence->right_active = false;
        }
        if ((raw == 8U || raw == 12U) &&
            (!evidence->saw_inner_left || (course->cue != FIRM_LEFT && now - evidence->left_at > 75U)))
            raw = 4U;
    }
    course_update(course, raw, now);
}

#endif
