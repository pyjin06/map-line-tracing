#ifndef RACING_LINE46_H
#define RACING_LINE46_H

#include "speed45.h"

/* Set both from a measured 44-cyan start-to-corner window to expose mode 5. */
#ifndef FIRST46_FROM_MS
#define FIRST46_FROM_MS 0U
#endif
#ifndef FIRST46_UNTIL_MS
#define FIRST46_UNTIL_MS 0U
#endif

typedef enum {
    LINE46_BASE, LINE46_INSIDE, LINE46_LINK, LINE46_CORNERS, LINE46_TREND,
#if FIRST46_UNTIL_MS > FIRST46_FROM_MS
    LINE46_FIRST,
#endif
    LINE46_COUNT
} LineMode46;

enum {
    ARC46_CONFIRM_MS = 8U,
    INSIDE46_WINDOW_MS = 32U,
    INSIDE46_TARGET_MS = 8U,
    INSIDE46_CENTER_PWM = 335,
    LINK46_WINDOW_MS = 24U,
    ORDINARY46_WINDOW_MS = 24U,
    ORDINARY46_INNER_PWM = 90,
    TREND46_CONFIRM_MS = 4U,
    TREND46_WINDOW_MS = 18U,
    TREND46_GROW_PWM = 180,
    TREND46_RETURN_PWM = 340,
    TREND46_PAIR_RETURN_PWM = -180
};

typedef struct {
    uint32_t firm_since, last_firm;
    int8_t firm_side, side;
} ArcMemory46;

typedef struct {
    SpeedHistory45 ir;
    ArcMemory46 arc;
    uint32_t ordinary_since;
    bool ordinary_active;
} LineState46;

static inline int firm_side46(uint8_t raw) {
    CourseCue cue = course_cue(raw);
    return cue == FIRM_LEFT ? -1 : cue == FIRM_RIGHT ? 1 : 0;
}

static inline bool ordinary_left46(const Course *c) {
    return c->fault == COURSE_OK &&
           (c->phase == BOTTOM_LEFTS || c->phase == UPPER_ENTRY || c->phase == TOP_LEFTS);
}

static inline bool offset_section46(const Course *c, int side) {
    if (side < 0)
        return c->fault == COURSE_OK && (c->phase == BOTTOM_LEFTS || c->phase == TOP_LEFTS);
    return c->fault == COURSE_OK && c->phase == LOWER_U;
}

/* Firm evidence may bridge only center and the explicitly selected inner sensor. */
static inline DriveCommand arc_command46(LineState46 *s, const Course *c, DriveCommand bc,
                                         uint8_t raw, uint32_t now, bool offset) {
    ArcMemory46 *arc = &s->arc;
    int firm = firm_side46(raw);
    if (firm != arc->firm_side) {
        arc->firm_side = (int8_t)firm;
        arc->firm_since = now;
    }
    if (firm) {
        if (arc->side != firm) arc->side = 0;
        if (now - arc->firm_since >= ARC46_CONFIRM_MS && (!offset || offset_section46(c, firm))) {
            arc->side = (int8_t)firm;
            arc->last_firm = now;
        }
        return bc;
    }
    if (!arc->side) return bc;

    uint32_t window = offset ? INSIDE46_WINDOW_MS : LINK46_WINDOW_MS;
    if (now - arc->last_firm >= window || (offset && !offset_section46(c, arc->side))) {
        arc->side = 0;
        return bc;
    }
    uint8_t same = arc->side < 0 ? 4U : 2U;
    uint8_t outside = arc->side < 0 ? 2U : 4U;
    if (raw == 6U) return drive32(arc->side, offset ? INSIDE46_CENTER_PWM : 0, PWM_MAX);
    if (raw == same) return offset ? bc : drive32(arc->side, 0, PWM_MAX);
    if (offset && raw == outside && s->ir.previous == 6U && now - s->ir.since < INSIDE46_TARGET_MS)
        return drive32(0, 0, PWM_MAX);
    arc->side = 0;
    return bc;
}

static inline DriveCommand corner_command46(LineState46 *s, const Course *c,
                                            DriveCommand bc, uint8_t raw, uint32_t now) {
    if (!ordinary_left46(c) || (raw != 12U && raw != 14U)) {
        s->ordinary_active = false;
        return bc;
    }
    if (!s->ordinary_active) {
        s->ordinary_since = now;
        s->ordinary_active = true;
    }
    if (now - s->ordinary_since < ORDINARY46_WINDOW_MS)
        return drive32(-1, ORDINARY46_INNER_PWM, PWM_MAX);
    return bc;
}

static inline DriveCommand trend_command46(const SpeedHistory45 *ir, DriveCommand bc,
                                           uint8_t raw, uint32_t now) {
    if (ir->previous_ms < TREND46_CONFIRM_MS || now - ir->since >= TREND46_WINDOW_MS) return bc;
    if (raw == 2U || raw == 4U) {
        if (ir->previous == 6U) return drive32(bc.side, TREND46_GROW_PWM, PWM_MAX);
        if (firm_side46(ir->previous) == bc.side)
            return drive32(bc.side, TREND46_RETURN_PWM, PWM_MAX);
    }
    if ((raw == 3U && ir->previous == 1U) || (raw == 12U && ir->previous == 8U))
        return drive32(bc.side, TREND46_PAIR_RETURN_PWM, PWM_MAX);
    return bc;
}

static inline DriveCommand racing_command46(LineMode46 mode, LineState46 *s, const Course *c,
                                            DriveCommand bc, uint8_t raw, uint32_t now,
                                            uint32_t started_at) {
    /* Give the original U-turn and all-black handling priority. */
    if (mode == LINE46_BASE) return bc;
    if (c->phase == UPPER_U || raw == 0U || raw == 15U) {
        s->arc = (ArcMemory46){0};
        s->ordinary_active = false;
        s->ir.raw = UINT8_MAX;
        return bc;
    }

    observe_speed45(&s->ir, raw, now);
#if FIRST46_UNTIL_MS <= FIRST46_FROM_MS
    (void)started_at;
#endif
    switch (mode) {
    case LINE46_INSIDE: return arc_command46(s, c, bc, raw, now, true);
    case LINE46_LINK: return arc_command46(s, c, bc, raw, now, false);
    case LINE46_CORNERS: return corner_command46(s, c, bc, raw, now);
    case LINE46_TREND: return trend_command46(&s->ir, bc, raw, now);
#if FIRST46_UNTIL_MS > FIRST46_FROM_MS
    case LINE46_FIRST: {
        uint32_t elapsed = now - started_at;
        if (elapsed - FIRST46_FROM_MS < FIRST46_UNTIL_MS - FIRST46_FROM_MS &&
            c->phase == DEPART && c->fault == COURSE_OK && raw == 4U)
            return shape_command45(&speed_profiles45[9], &s->ir, c, bc, raw, now);
        return bc;
    }
#endif
    default: return bc;
    }
}

#endif
