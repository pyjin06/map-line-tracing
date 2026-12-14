#ifndef U_SHORTCUT47_H
#define U_SHORTCUT47_H

#include "upper_turn44.h"

typedef enum {
    U47_TRACK, U47_PIVOT, U47_ARC, U47_REACQUIRE, U47_RECOVER, U47_STOP
} ShortcutStage47;

typedef enum { U47_EDGE, U47_INNER, U47_CENTER } ReacquireStage47;

enum {
    PIVOT47_REQUEST_MS = 40U,
    PIVOT47_REVERSE_MIN_MS = 24U,
    ARC47_DEFAULT_PWM = 150,
    ARC47_LOWER_WORK = 2600U,       /* Difference in applied PWM integrated over ms. */
    ARC47_UPPER_WORK = 4600U,
    GAP47_LOWER_MS = 5U,
    GAP47_UPPER_MS = 8U,
    EDGE47_CONFIRM_MS = 2U,
    INNER47_CONFIRM_MS = 2U,
    CENTER47_LOWER_MS = 8U,
    CENTER47_UPPER_MS = 12U,
    CENTER47_PWM = 320,
    REACQUIRE47_MAX_MS = 32U,
    NO_LINE47_GRACE_MS = 32U,
    RECOVER47_MAX_MS = 80U,
    RECOVER47_CENTER_MS = 12U
};

typedef struct {
    CoursePhase target;
    uint16_t max_ms;
    int16_t arc_inner;
} ShortcutProfile47;

static const ShortcutProfile47 shortcut_profiles47[] = {
    [0] = {0},
    [1] = {LOWER_U,  80U, ARC47_DEFAULT_PWM},
    [2] = {LOWER_U, 120U, ARC47_DEFAULT_PWM},
    [3] = {LOWER_U, 160U, ARC47_DEFAULT_PWM},
    [4] = {UPPER_U, 120U, ARC47_DEFAULT_PWM},
    [5] = {LOWER_U, 120U,   0},
    [6] = {LOWER_U, 120U, 100},
    [7] = {LOWER_U, 120U, 200},
};
enum { SHORTCUT47_COUNT = sizeof(shortcut_profiles47) / sizeof(shortcut_profiles47[0]) };

typedef struct {
    uint32_t started, sampled_at, stage_at, evidence_at, fault_at;
    uint32_t arc_work;
    uint16_t reverse_ms;
    ShortcutStage47 stage;
    ReacquireStage47 evidence;
    int8_t line_side;
    bool attempted, white, no_line_fault, recovery_center, blocked_stripe;
} Shortcut47;

static inline bool turning47(const Shortcut47 *s) {
    return s->stage == U47_PIVOT || s->stage == U47_ARC || s->stage == U47_REACQUIRE;
}

static inline int edge_side47(uint8_t raw) {
    CourseCue cue = course_cue(raw);
    return cue == FIRM_LEFT ? -1 : cue == FIRM_RIGHT ? 1 : 0;
}

static inline void recover47(Shortcut47 *s, uint32_t now) {
    s->stage = U47_RECOVER;
    s->stage_at = now;
    s->recovery_center = false;
}

static inline bool course_lost47(Shortcut47 *s, const ShortcutProfile47 *p,
                                 const Course *course, uint32_t now) {
    if (course->fault == COURSE_NO_LINE) {
        if (!s->no_line_fault) {
            s->no_line_fault = true;
            s->fault_at = now;
        }
        return now - s->fault_at >= NO_LINE47_GRACE_MS;
    }
    return course->fault != COURSE_OK || course->phase != p->target;
}

static inline void watch_arc47(Shortcut47 *s, const ShortcutProfile47 *p,
                                uint8_t raw, uint32_t now) {
    if (raw == 0U) {
        if (!s->white) s->evidence_at = now;
        s->white = true;
        return;
    }

    bool upper = p->target == UPPER_U;
    bool departed = s->white && now - s->evidence_at >= (upper ? GAP47_UPPER_MS : GAP47_LOWER_MS);
    s->white = false;
    int side = edge_side47(raw);
    if (departed && side && s->arc_work >= (upper ? ARC47_UPPER_WORK : ARC47_LOWER_WORK)) {
        s->stage = U47_REACQUIRE;
        s->stage_at = s->evidence_at = now;
        s->evidence = U47_EDGE;
        s->line_side = (int8_t)side;
    }
}

static inline void reacquire47(Shortcut47 *s, const ShortcutProfile47 *p,
                                uint8_t raw, uint32_t now) {
    uint8_t inner = s->line_side < 0 ? 4U : 2U;
    uint32_t held = now - s->evidence_at;
    if (now - s->stage_at < REACQUIRE47_MAX_MS) {
        if (s->evidence == U47_EDGE) {
            if (edge_side47(raw) == s->line_side) return;
            if (raw == inner && held >= EDGE47_CONFIRM_MS) {
                s->evidence = U47_INNER;
                s->evidence_at = now;
                return;
            }
        } else if (s->evidence == U47_INNER) {
            if (raw == inner) return;
            if (raw == 6U && held >= INNER47_CONFIRM_MS) {
                s->evidence = U47_CENTER;
                s->evidence_at = now;
                return;
            }
        } else if (raw == 6U) {
            uint32_t center_ms = p->target == UPPER_U ? CENTER47_UPPER_MS : CENTER47_LOWER_MS;
            if (held >= center_ms) s->stage = U47_TRACK;
            return;
        }
    }

    /* A broken sequence needs a fresh gap. The original deadline still applies. */
    s->stage = U47_ARC;
    watch_arc47(s, p, raw, now);
}

static inline void update_shortcut47(Shortcut47 *s, const ShortcutProfile47 *p,
                                     CoursePhase previous, const Course *course,
                                     uint8_t raw, uint32_t now, int left_applied, int right_applied) {
    if (s->stage == U47_TRACK && !s->attempted && p->max_ms &&
        course->phase == p->target && course->fault == COURSE_OK &&
        previous == (p->target == LOWER_U ? BOTTOM_LEFTS : UPPER_ENTRY) &&
        edge_side47(raw) == 1) {
        s->stage = U47_PIVOT;
        s->started = s->sampled_at = now;
        s->attempted = true;
    } else if (turning47(s)) {
        uint32_t elapsed = now - s->started;
        uint32_t dt = now - s->sampled_at;
        s->sampled_at = now;
        if (elapsed >= p->max_ms || course_lost47(s, p, course, now)) {
            recover47(s, now);
        } else if (s->stage == U47_PIVOT) {
            if (left_applied == PWM_MAX && right_applied == -PWM_MAX)
                s->reverse_ms += (uint16_t)dt;
            if (elapsed >= PIVOT47_REQUEST_MS) {
                if (s->reverse_ms < PIVOT47_REVERSE_MIN_MS) recover47(s, now);
                else s->stage = U47_ARC;
            }
        } else if (s->stage == U47_ARC) {
            if (left_applied > right_applied && right_applied >= 0)
                s->arc_work += (uint32_t)(left_applied - right_applied) * dt;
            watch_arc47(s, p, raw, now);
        } else {
            reacquire47(s, p, raw, now);
        }
    } else if (s->stage == U47_RECOVER) {
        if (now - s->stage_at >= RECOVER47_MAX_MS) {
            s->stage = U47_STOP;
        } else if (raw == 6U) {
            if (!s->recovery_center) s->evidence_at = now;
            s->recovery_center = true;
            if (now - s->evidence_at >= RECOVER47_CENTER_MS) s->stage = U47_TRACK;
        } else {
            s->recovery_center = false;
        }
    }

    if (raw != 15U) s->blocked_stripe = false;
    else if (s->stage != U47_TRACK) s->blocked_stripe = true;
}

static inline DriveCommand shortcut_command47(const Shortcut47 *s, const ShortcutProfile47 *p,
                                               DriveCommand bc) {
    switch (s->stage) {
    case U47_PIVOT: return drive32(1, -PWM_MAX, PWM_MAX);
    case U47_ARC: return drive32(1, p->arc_inner, PWM_MAX);
    case U47_REACQUIRE:
        if (s->evidence == U47_CENTER) return drive32(0, 0, CENTER47_PWM);
        if (s->evidence == U47_INNER) return drive32(s->line_side, INNER_PWM, PWM_MAX);
        return drive32(1, p->arc_inner, PWM_MAX);
    case U47_STOP: return (DriveCommand){0};
    default: return bc;
    }
}

#endif
