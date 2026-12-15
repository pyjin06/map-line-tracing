#ifndef STRAIGHT_BALANCE52_H
#define STRAIGHT_BALANCE52_H

#include <string.h>
#include "encoder34.h"
#include "fast_drive.h"

enum {
    BALANCE52_WINDOW_MS = 30,
    BALANCE52_SLOTS = BALANCE52_WINDOW_MS + 1,
    BALANCE52_MIN_COUNTS = 4,
    BALANCE52_MAX_COUNTS_PER_MS = 128,
    BALANCE52_PAIR_TOLERANCE = 4,
    BALANCE52_PAIR_DIVISOR = 8,
    BALANCE52_DEADBAND_COUNTS = 4,
    BALANCE52_DEADBAND_DIVISOR = 50
};

static const uint8_t balance_limits52[] = {0, 15, 30, 50};
enum { MODE52_COUNT = sizeof(balance_limits52) / sizeof(balance_limits52[0]) };

typedef struct {
    uint32_t last_at;
    uint16_t counts[BALANCE52_SLOTS][4];
    uint8_t newest, samples;
} StraightBalance52;

/* One TIM2-5 snapshot per eligible millisecond. A missing tick invalidates
 * the window. Limit single-step deltas before trusting wraparound arithmetic. */
static inline int balance_trim52(StraightBalance52 *s, const uint16_t counts[4],
                                 uint32_t now, int limit) {
    if (s->samples == 0 || now - s->last_at != 1U) {
        s->last_at = now;
        s->newest = 0;
        s->samples = 1;
        memcpy(s->counts[0], counts, sizeof(s->counts[0]));
        return 0;
    }

    for (unsigned i = 0; i < 4U; ++i) {
        int step = forward34(i, delta34(counts[i], s->counts[s->newest][i]));
        if (step < 0 || step > BALANCE52_MAX_COUNTS_PER_MS) {
            s->samples = 0;
            return 0;
        }
    }

    s->last_at = now;
    s->newest = (uint8_t)((s->newest + 1U) % BALANCE52_SLOTS);
    memcpy(s->counts[s->newest], counts, sizeof(s->counts[0]));
    if (s->samples < BALANCE52_SLOTS) ++s->samples;
    if (s->samples < BALANCE52_SLOTS) return 0;

    const uint16_t *oldest = s->counts[(s->newest + 1U) % BALANCE52_SLOTS];
    int moved[4];
    for (unsigned i = 0; i < 4U; ++i)
        moved[i] = forward34(i, delta34(counts[i], oldest[i]));

    for (unsigned side = 0; side < 2U; ++side) {
        int rear = moved[side], front = moved[2U + side];
        int larger = rear > front ? rear : front;
        int tolerance = larger / BALANCE52_PAIR_DIVISOR;
        if (tolerance < BALANCE52_PAIR_TOLERANCE) tolerance = BALANCE52_PAIR_TOLERANCE;
        if (rear < BALANCE52_MIN_COUNTS || front < BALANCE52_MIN_COUNTS ||
            abs34(front - rear) > tolerance) return 0;
    }

    // Compare the sum of both encoders on each side in count units.
    int left = moved[0] + moved[2], right = moved[1] + moved[3];
    int faster = left > right ? left : right;
    int slower = left > right ? right : left;
    int deadband = faster / BALANCE52_DEADBAND_DIVISOR;
    if (deadband < 2 * BALANCE52_DEADBAND_COUNTS) deadband = 2 * BALANCE52_DEADBAND_COUNTS;
    int excess = faster - slower - deadband;
    if (excess <= 0 || 2 * slower < faster) return 0;

    int trim = PWM_MAX * excess / faster;
    if (trim > limit) trim = limit;
    return left > right ? trim : -trim;
}

#endif
