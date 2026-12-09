#ifndef FINISH_APPROACH_H
#define FINISH_APPROACH_H

#include <stdint.h>

enum { STRIPE_APPROACH_MS=70, STRIPE_GAP_MS=12, STRIPE_CONFIRM_MS=2, STRIPE_HOLD_MS=14 };

typedef struct {
    uint32_t first_inside, last_inside, black_since;
    uint8_t inside_hits, crossing, pending, last_mask;
} FinishApproach;

/* A physical stripe spans all four sensors on the return straight. A
   momentary all-black reading midway through a turn has a different approach. */
static inline int finish_approach(FinishApproach *a, uint8_t raw, uint32_t now) {
    if (a->inside_hits && now-a->last_inside>STRIPE_GAP_MS) a->inside_hits=0;

    if (raw==15U) {
        if (!a->crossing) {
            a->crossing=1;
            a->black_since=now;
            a->pending=a->inside_hits==6U &&
                       a->last_inside-a->first_inside>=STRIPE_APPROACH_MS;
            if (!a->pending) a->inside_hits=0;
        }
        return a->pending && now-a->black_since>=STRIPE_CONFIRM_MS;
    }

    a->crossing=0;
    a->pending=0;
    a->last_mask=raw;
    if (raw==2U || raw==4U || raw==6U) {
        if (!a->inside_hits) a->first_inside=now;
        a->inside_hits|=raw;
        a->last_inside=now;
    }
    return 0;
}

static inline uint8_t stripe_steering_mask(const FinishApproach *a, uint8_t raw,
                                           uint32_t now, int armed) {
    if (raw==15U && armed && !a->pending && now-a->black_since<STRIPE_HOLD_MS)
        return a->last_mask;
    return raw;
}

#endif
