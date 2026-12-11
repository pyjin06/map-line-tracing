#ifndef ADAPTIVE33_H
#define ADAPTIVE33_H

#include "steering32.h"

enum { STABILITY33=1, HISTORY33=2 };

typedef struct {
    int high, low, inner, stable_ms, ramp_step, ramp_ms, penalty, hold_ms, middle, edge, policy;
} Adaptive33;

typedef struct {
    Steering32 guide;
    FastSteering history;
    uint32_t center_at, ramp_at, disturbed_at, changed_at, last_event_at;
    uint8_t previous, score;
    int8_t last_direction;
    int output_cap;
    bool initialized;
} AdaptiveState33;

static inline int adaptive_cap33(AdaptiveState33 *s, const Adaptive33 *p, uint8_t raw, uint32_t now) {
    Reading32 reading=reading32(raw);
    bool centered=raw==6U;
    bool hard=reading.kind==PAIR32 || reading.kind==EDGE32;
    bool previous_hard=reading32(s->previous).kind==PAIR32 || reading32(s->previous).kind==EDGE32;
    if (!s->initialized) {
        s->initialized=true;
        s->previous=raw;
        s->output_cap=p->low;
        s->center_at=s->ramp_at=s->disturbed_at=s->changed_at=s->last_event_at=now;
    }
    if (raw!=s->previous) {
        s->changed_at=now;
        if (centered) s->center_at=s->ramp_at=now;
    }
    if (p->policy&HISTORY33) {
        uint32_t elapsed=now-s->last_event_at;
        if (elapsed>=24U) {
            unsigned drop=elapsed/24U;
            s->score=(uint8_t)(drop>=s->score ? 0 : s->score-drop);
            s->last_event_at=now;
        }
        bool direction=reading.side && reading.kind!=SPLIT32 && reading.kind!=LOST32;
        bool crossed=direction && s->last_direction && reading.side!=s->last_direction;
        unsigned add=(crossed?3U:0U) + (hard && !previous_hard?2U:0U) + (!raw && s->previous?4U:0U);
        if (add) {
            unsigned score=s->score+add;
            s->score=(uint8_t)(score>16U?16U:score);
            s->last_event_at=now;
        }
        if (direction) s->last_direction=(int8_t)reading.side;
        if (s->score>=5U || (!centered && raw!=15U && now-s->changed_at>=34U)) s->disturbed_at=now;
    }
    bool hold=(p->policy&HISTORY33) && now-s->disturbed_at<(uint32_t)p->hold_ms;
    int low=p->low-(hold ? p->penalty : 0);
    if (low<180) low=180;
    if (low<=p->inner) low=p->inner+1;
    int cap=low;
    if (!centered) {
        s->output_cap=low;
        s->ramp_at=now;
    } else if (hold || ((p->policy&STABILITY33) && now-s->center_at<(uint32_t)p->stable_ms)) {
        s->output_cap=low;
        s->ramp_at=now;
    } else if (p->policy&STABILITY33) {
        if (now-s->ramp_at>=(uint32_t)p->ramp_ms) {
            s->output_cap+=p->ramp_step;
            if (s->output_cap>p->high) s->output_cap=p->high;
            s->ramp_at=now;
        }
        cap=s->output_cap;
    } else {
        cap=p->high;
    }
    s->previous=raw;
    return cap;
}

static inline DriveCommand adaptive33(AdaptiveState33 *s, const Adaptive33 *p, uint8_t raw, uint32_t now) {
    int cap=adaptive_cap33(s,p,raw,now);
    Tuning32 steering={.strategy=2,.cap=cap,.inner=p->inner,.middle=p->middle,.edge=p->edge,.confirm_ms=12};
    return steer32(&s->guide,&s->history,&steering,raw,now);
}

#endif
