#ifndef COURSE_CONTROL_H
#define COURSE_CONTROL_H

#include "fast_drive.h"
#include "course_trial.h"

typedef enum {
    DEPART, BOTTOM_LEFTS, LOWER_U, LOWER_EXIT, MID_STRAIGHT,
    UPPER_ENTRY, UPPER_U, TOP_LEFTS, HOME_STRAIGHT, SENSOR_ONLY
} CoursePhase;
typedef enum { U_NONE, U_ENTRY, U_TURN, U_REACQUIRE, U_EXIT } UStage;
typedef enum { COURSE_OK, COURSE_CONFLICT, COURSE_NO_LINE, COURSE_STALLED } CourseFault;
typedef enum { NO_CUE, FIRM_LEFT, FIRM_RIGHT, CENTER, RIGHT_APPROACH } CourseCue;

enum {
    FIRM_MS = 12, ENTRY_MS = 4, CENTER_WITNESS_MS = 4, EXIT_MS = 14,
    MID_CENTER_MS = 36, HOME_CENTER_MS = 58, CONFLICT_MS = 28,
    LOST_EVIDENCE_MS = 70, WATCHDOG_MS = 4800, AMBIGUITY_MS = 18,
    APPROACH_MIN_MS = 10, APPROACH_MAX_MS = 30
};
enum { HINT_RIGHT = 1, PACE_CAP = 2, PACE_APPROACH = 4, PACE_REACQUIRE = 8 };

typedef struct {
    CoursePhase phase;
    UStage u;
    CourseFault fault;
    CourseCue cue;
    uint32_t phase_at, cue_at, clean_at, right_at;
    bool center_witness;
} Course;

typedef struct { int ordinary, lower, upper; } CoursePace;

static inline CoursePace course_pace(uint8_t profile) {
    static const CoursePace presets[] = {{399, 399, 399}, {385, 370, 340}, {385, 340, 370}};
    return presets[profile];
}

static inline bool course_in_u(CoursePhase phase) { return phase == LOWER_U || phase == UPPER_U; }

static inline CourseCue course_cue(uint8_t raw) {
    if (raw == 8 || raw == 12) return FIRM_LEFT;
    if (raw == 1 || raw == 3) return FIRM_RIGHT;
    if (raw == 6) return CENTER;
    if (raw == 2 || raw == 7) return RIGHT_APPROACH;
    return NO_CUE;
}

static inline void course_begin(Course *course, uint32_t now) {
    *course = (Course){.phase_at = now, .cue_at = now, .clean_at = now, .right_at = now};
}

static inline void course_phase(Course *course, CoursePhase phase, uint32_t now) {
    course->phase = phase;
    course->phase_at = now;
    course->u = course_in_u(phase) ? U_TURN : U_NONE;
    course->center_witness = false;
    if (course->u == U_TURN) course->right_at = now;
}

static inline void course_fallback(Course *course, CourseFault fault, uint32_t now) {
    course_phase(course, SENSOR_ONLY, now);
    course->fault = fault;
}

static inline void course_update(Course *course, uint8_t raw, uint32_t now) {
    if (course->phase == SENSOR_ONLY) return;
    CourseCue cue = course_cue(raw);
    if (course->cue != cue) {
        course->cue = cue;
        course->cue_at = now;
    }
    uint32_t held = now - course->cue_at;
    if (cue != NO_CUE || raw == 4 || raw == 14) course->clean_at = now;
    if (now - course->clean_at >= LOST_EVIDENCE_MS) {
        course_fallback(course, COURSE_NO_LINE, now);
        return;
    }
    if (now - course->phase_at >= WATCHDOG_MS) {
        course_fallback(course, COURSE_STALLED, now);
        return;
    }

    if (course->phase == BOTTOM_LEFTS || course->phase == UPPER_ENTRY) {
        if (cue == FIRM_RIGHT && held >= FIRM_MS) {
            course_phase(course, course->phase == BOTTOM_LEFTS ? LOWER_U : UPPER_U, now);
        } else {
            bool right = cue == FIRM_RIGHT || cue == RIGHT_APPROACH;
            course->u = right && (course->u == U_ENTRY || held >= ENTRY_MS) ? U_ENTRY : U_NONE;
        }
        return;
    }
    if (course_in_u(course->phase)) {
        if (cue == FIRM_RIGHT) {
            course->right_at = now;
            course->u = U_TURN;
            course->center_witness = false;
        } else if (cue == CENTER) {
            if (held >= CENTER_WITNESS_MS) course->center_witness = true;
            if (held >= EXIT_MS) course->u = U_EXIT;
            else if (course->u != U_EXIT) course->u = U_REACQUIRE;
        } else if (cue == FIRM_LEFT) {
            if (held >= FIRM_MS && course->center_witness)
                course_phase(course, course->phase == LOWER_U ? LOWER_EXIT : TOP_LEFTS, now);
            else if (held >= CONFLICT_MS) course_fallback(course, COURSE_CONFLICT, now);
        }
        return;
    }
    if (cue == FIRM_RIGHT && held >= CONFLICT_MS) {
        course_fallback(course, COURSE_CONFLICT, now);
    } else if (cue == FIRM_LEFT && held >= FIRM_MS) {
        if (course->phase == DEPART) course_phase(course, BOTTOM_LEFTS, now);
        else if (course->phase == MID_STRAIGHT) course_phase(course, UPPER_ENTRY, now);
        else if (course->phase == HOME_STRAIGHT) course_phase(course, TOP_LEFTS, now);
    } else if (cue == CENTER) {
        if (course->phase == LOWER_EXIT && held >= MID_CENTER_MS)
            course_phase(course, MID_STRAIGHT, now);
        else if (course->phase == TOP_LEFTS && held >= HOME_CENTER_MS)
            course_phase(course, HOME_STRAIGHT, now);
    }
}

static inline unsigned course_confidence(const Course *course) {
    if (course->phase == SENSOR_ONLY) return 0;
    if (course->phase == DEPART) return 1;
    return course->phase == HOME_STRAIGHT ? 3 : 2;
}

static inline bool course_finish_allowed(const Course *course) {
    /* Once lost, revert to the 28 rule. Never infer the finish from the phase
     * alone: the caller still requires the independent all-black predicate. */
    return course->phase == HOME_STRAIGHT || course->phase == SENSOR_ONLY;
}

static inline DriveCommand course_steering(const Course *course, const CourseSettings *settings,
                                            DriveCommand base, uint8_t raw, uint32_t now,
                                            unsigned *action) {
    *action = 0;
    CourseMode mode = settings->mode;
    if (mode == COURSE_BASE || course->phase == SENSOR_ONLY) return base;
    bool upper = course->phase == UPPER_ENTRY || course->phase == UPPER_U;
    bool u_control = mode == MAP_COMBINED || mode == BOTH_U || (mode == UPPER_U_ONLY && upper);
    bool direction = u_control || mode == MAP_DIR;
    bool pace = mode == MAP_SPEED || mode == MAP_COMBINED;
    bool turning = course->u == U_TURN || course->u == U_REACQUIRE;
    bool ambiguous = raw == 0 || raw == 9 || raw == 5 || raw == 10;
    if (direction && turning && ambiguous && now - course->right_at <= AMBIGUITY_MS &&
        base.side != 1) {
        base = (DriveCommand){PWM_MAX, -PWM_MAX, 1};
        *action |= HINT_RIGHT;
    }

    CoursePace profile = course_pace(settings->profile);
    int u_cap = upper ? profile.upper : profile.lower;
    int cap = PWM_MAX;
    if (pace && (raw == 1 || raw == 3 || raw == 8 || raw == 12 || raw == 7 || raw == 14))
        cap = profile.ordinary;
    if ((pace || u_control) && base.side == 1 && (course->u == U_ENTRY || turning) &&
        (raw == 1 || raw == 2 || raw == 3 || raw == 7 || (*action & HINT_RIGHT))) {
        cap = u_cap;
    } else if (u_control && course->u == U_REACQUIRE && raw == 6) {
        cap = u_cap;
        if (cap < PWM_MAX) *action |= PACE_REACQUIRE;
    } else if (pace && raw == 6 && (course->phase == BOTTOM_LEFTS || course->phase == UPPER_ENTRY) &&
               now - course->cue_at >= APPROACH_MIN_MS && now - course->cue_at < APPROACH_MAX_MS) {
        cap = u_cap;
        if (cap < PWM_MAX) *action |= PACE_APPROACH;
    }
    if (base.left > cap || base.right > cap) *action |= PACE_CAP;
    if (base.left > cap) base.left = cap;
    if (base.right > cap) base.right = cap;
    return base;
}

#endif
