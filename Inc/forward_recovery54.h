#ifndef FORWARD_RECOVERY54_H
#define FORWARD_RECOVERY54_H

#include <stdbool.h>
#include <stdint.h>

enum {
    RECOVERY54_CENTER_MS = 12U,
    RECOVERY54_WEAK_MS = 4U,
    RECOVERY54_LIMIT_MS = 12U
};

typedef struct {
    uint32_t since;
    uint8_t raw;
    int8_t side;
    bool armed;
} ForwardRecovery54;

static inline int recovery_side54(ForwardRecovery54 *s, uint8_t raw, uint32_t now,
                                  bool upper_hold) {
    if (upper_hold) {
        *s = (ForwardRecovery54){0};
        return 0;
    }

    if (raw != s->raw) {
        uint32_t age = now - s->since;
        if (s->raw == 6U && age >= RECOVERY54_CENTER_MS) s->armed = true;

        int8_t weak_side = s->raw == 4U ? -1 : s->raw == 2U ? 1 : 0;
        s->side = raw == 0U && s->armed && age >= RECOVERY54_WEAK_MS ? weak_side : 0;
        // Any loss, strong cue or ambiguous cue consumes the stable-center evidence.
        if (raw != 6U && raw != 4U && raw != 2U) s->armed = false;
        s->raw = raw;
        s->since = now;
    }
    if (s->side && now - s->since >= RECOVERY54_LIMIT_MS) s->side = 0;
    return s->side;
}

#endif
