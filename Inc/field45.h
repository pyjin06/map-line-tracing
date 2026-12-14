#ifndef FIELD45_H
#define FIELD45_H

#include "diag33.h"
#include "field_trial.h"

enum { FINISH45_ARM_MS = 150U, FINISH45_DELAY_MS = 7000U };

static inline bool finish_ready45(bool *armed, uint32_t elapsed, uint16_t earliest, uint8_t raw) {
    if (raw != 15U) {
        if (elapsed >= FINISH45_ARM_MS) *armed = true;
    } else if (elapsed < earliest) {
        *armed = false;
    }
    return *armed && elapsed >= earliest;
}

typedef struct {
    Panel33 keys;
    uint8_t mode;
    bool delayed_finish;
} FieldPanel45;

static inline void panel_keys45(FieldPanel45 *p, uint8_t buttons, uint32_t now, unsigned mode_count) {
    unsigned action = keys_pages33(&p->keys, buttons, now, 2U);
    if (action == D33_NEXT_MODE) {
        p->mode = (uint8_t)((p->mode + 1U) % mode_count);
    } else if (action == D34_CALIBRATE) {
        p->mode = (uint8_t)((p->mode + mode_count - 1U) % mode_count);
        p->keys.page = 0;
        p->keys.epoch = now;
    } else if (action == D33_NEXT_FINISH) {
        p->delayed_finish = !p->delayed_finish;
    }
}

static inline int panel_led45(const FieldPanel45 *p, const RunDiag33 *diag, uint32_t now) {
    uint32_t elapsed = now - p->keys.epoch;
    if (p->keys.page == 0U) {
        uint32_t t = elapsed % 4200U;
        if (t < 450U) return LED_CYAN;
        if (t >= 600U && t < 850U && p->mode >= 10U) return LED_BLUE;
        if (t >= 1000U && t < 3400U) return pulse33(t - 1000U, p->mode % 10U, LED_WHITE);
        if (t >= 3620U && t < 4000U) return p->delayed_finish ? LED_YELLOW : LED_GREEN;
        return 0;
    }

    uint32_t t = elapsed % 3400U;
    if (t < 450U) return LED_BLUE;
    if (t < 650U || !diag->started) return 0;
    const bool flags[] = {diag->fault != 0U, diag->upper_seen, diag->upper_used, diag->finish_called};
    unsigned slot = (t - 650U) / 600U;
    if (slot >= sizeof(flags) / sizeof(flags[0]) || (t - 650U) % 600U >= 290U) return 0;
    return flags[slot] ? LED_GREEN : LED_RED;
}

#endif
