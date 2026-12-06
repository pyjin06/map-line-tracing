#include "trial_keys.h"

enum {
    KEY2_MASK=1U, KEY3_MASK=2U, BOTH_KEYS=3U,
    DEBOUNCE_MS=40U, MODE_HOLD_MS=800U,
    UNSAMPLED=0xFFU
};

static uint8_t last_raw=UNSAMPLED;
static uint8_t seen, single, locked;
static uint32_t changed_at;

void trial_keys_lock(void) {
    last_raw=UNSAMPLED;
    seen=0U;
    single=0U;
    locked=1U;
}

void trial_keys_update(uint32_t now, uint8_t buttons, FieldMode *mode, int8_t *requested_x) {
    buttons &= BOTH_KEYS;
    if (buttons!=last_raw) {
        last_raw=buttons;
        changed_at=now;
    }
    uint32_t held=now-changed_at;
    if (locked) {
        if (buttons==0U && held>=DEBOUNCE_MS) locked=0U;
        return;
    }

    /* Remember a second key even if its overlap is shorter than debounce. */
    seen |= buttons;
    if (buttons==BOTH_KEYS && held>=MODE_HOLD_MS) {
        switch (*mode) {
        case FIELD_SENSOR:      *mode=FIELD_PROGRESSIVE; break;
        case FIELD_PROGRESSIVE: *mode=FIELD_EXIT; break;
        default:                *mode=FIELD_SENSOR; break;
        }
        trial_keys_lock();
        return;
    }

    if (held<DEBOUNCE_MS) return;
    if (buttons!=0U) {
        if (buttons!=BOTH_KEYS) single=buttons;
        return;
    }
    if (single==KEY2_MASK && seen==KEY2_MASK)
        *requested_x=(*requested_x==1) ? -1 : *requested_x+1;
    else if (single==KEY3_MASK && seen==KEY3_MASK)
        *requested_x=0;
    seen=0U;
    single=0U;
}
