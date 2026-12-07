#ifndef ARC_PACE_H
#define ARC_PACE_H

/* Include after the four encoder timer handles. Compare each wheel with its
   own signed forward rate measured during this run; no wiring order needed. */
#include <stdint.h>

enum { ARC_IDLE, ARC_STRAIGHT, ARC_FORWARD };
enum { ARC_SAMPLE_MS = 32, ARC_TRIM_MAX = 18 };
static TIM_HandleTypeDef *const arc_timer[] = {&htim2, &htim3, &htim4, &htim5};
static uint16_t arc_previous[4];
static int arc_reference[4], arc_candidate[4];
static uint32_t arc_sample_at;
static int arc_mode, arc_calibrated, arc_trim;

static void arc_open_window(uint32_t now)
{
    arc_sample_at = now;
    for (int i = 0; i < 4; ++i)
        arc_previous[i] = (uint16_t)__HAL_TIM_GET_COUNTER(arc_timer[i]);
}

static void arc_pace_reset(uint32_t now)
{
    arc_mode = ARC_IDLE;
    arc_calibrated = 0;
    arc_trim = 0;
    for (int i = 0; i < 4; ++i)
        arc_candidate[i] = 0;
    arc_open_window(now);
}

/* Call once per control sample. Gate straight calibration on settled, centered
   forward driving. Allow trim only while both sides are commanded forward and
   the line supports an arc. A mode transition discards the preceding window. */
static int arc_pace_update(uint32_t now, int stable_straight, int positive_arc)
{
    int mode = stable_straight ? ARC_STRAIGHT : positive_arc ? ARC_FORWARD : ARC_IDLE;
    uint32_t dt = now - arc_sample_at;
    if (mode != arc_mode || dt > 2U * ARC_SAMPLE_MS) {
        arc_open_window(now);
        arc_mode = mode;
        arc_trim = 0;
        for (int i = 0; i < 4; ++i)
            arc_candidate[i] = 0;
        return 0;
    }
    if (mode == ARC_IDLE || dt < ARC_SAMPLE_MS)
        return arc_trim;

    int rate[4];
    for (int i = 0; i < 4; ++i) {
        uint16_t count = (uint16_t)__HAL_TIM_GET_COUNTER(arc_timer[i]);
        int delta = (uint16_t)(count - arc_previous[i]);
        if (delta >= 32768) delta -= 65536;
        arc_previous[i] = count;
        rate[i] = delta * ARC_SAMPLE_MS / (int)dt;
    }
    arc_sample_at = now;

    if (mode == ARC_STRAIGHT && !arc_calibrated) {
        /* Two adjacent repeatable windows. At least eight counts gives a
           one-count error no more than 12.5% of the straight reference. */
        int repeatable = 1;
        for (int i = 0; i < 4; ++i) {
            int prev = arc_candidate[i];
            int magnitude = prev < 0 ? -prev : prev;
            int difference = rate[i] - prev;
            if (magnitude < 8 || magnitude > 16383 ||
                (rate[i] > -8 && rate[i] < 8) || rate[i] > 16383 || rate[i] < -16383 ||
                4 * difference > magnitude || -4 * difference > magnitude)
                repeatable = 0;
        }
        for (int i = 0; i < 4; ++i) {
            if (repeatable)
                arc_reference[i] = (rate[i] + arc_candidate[i]) / 2;
            arc_candidate[i] = rate[i];
        }
        arc_calibrated = repeatable;
    }
    if (mode != ARC_FORWARD || !arc_calibrated)
        return 0;

    /* A forward arc has two inner and two outer wheels. Reject stuck,
       reversed or outlying channels before estimating mean wheel speed. */
    int sorted[4];
    for (int i = 0; i < 4; ++i) {
        int percent = rate[i] * 100 / arc_reference[i];
        if (percent < 15 || percent > 170) {
            arc_trim = 0;
            return 0;
        }
        int j = i;
        while (j > 0 && sorted[j - 1] > percent) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = percent;
    }
    if (sorted[1] - sorted[0] > 20 || sorted[3] - sorted[2] > 20) {
        arc_trim = 0;
    } else {
        int mean = (sorted[0] + sorted[1] + sorted[2] + sorted[3]) / 4;
        int trim = (95 - mean) / 2;
        arc_trim = trim < 0 ? 0 : trim > ARC_TRIM_MAX ? ARC_TRIM_MAX : trim;
    }
    return arc_trim;
}

#endif
