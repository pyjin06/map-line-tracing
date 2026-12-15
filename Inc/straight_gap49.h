#ifndef STRAIGHT_GAP49_H
#define STRAIGHT_GAP49_H

#include <stdbool.h>
#include <stdint.h>

enum { CENTER49_MS = 30U };
static const uint8_t gap_limits49[] = {0U, 4U, 8U, 12U, 20U};
enum { MODE49_COUNT = sizeof(gap_limits49) / sizeof(gap_limits49[0]) };

typedef struct {
    uint32_t since;
    uint8_t raw;
    bool holding;
} StraightGap49;

/* since is the start of the current, uninterrupted IR pattern. */
static inline bool hold_straight49(StraightGap49 *gap, uint8_t raw, uint32_t now,
                                  uint8_t limit, bool upper_hold) {
    if (upper_hold) {
        gap->raw = UINT8_MAX;
        gap->holding = false;
        return false;
    }
    if (raw != gap->raw) {
        gap->holding = raw == 0U && gap->raw == 6U && now - gap->since >= CENTER49_MS;
        gap->raw = raw;
        gap->since = now;
    }
    if (gap->holding && now - gap->since >= limit) gap->holding = false;
    return gap->holding;
}

#endif
