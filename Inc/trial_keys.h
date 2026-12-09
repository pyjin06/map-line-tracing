#ifndef TRIAL_KEYS_H
#define TRIAL_KEYS_H
#include <stdint.h>

typedef enum {
    FIELD_MAP_05, FIELD_CARRY_20, FIELD_STRIPE_GUARD, FIELD_STRIPE_390,
    FIELD_MAX_21, FIELD_FORWARD_PD,
    FIELD_ADAPTIVE_CURVE, FIELD_MODE_COUNT
} FieldMode;

/* Same debounced release and 800 ms chord handling as field trial 14.
   Header-local so existing CubeIDE makefiles can still build just main.c. */
enum {
    KEY2_MASK=1U, KEY3_MASK=2U, BOTH_KEYS=3U,
    DEBOUNCE_MS=40U, MODE_HOLD_MS=800U,
    UNSAMPLED=0xFFU
};

static uint8_t last_raw=UNSAMPLED;
static uint8_t seen, single, locked;
static uint32_t changed_at;

static void trial_keys_lock(void) {
    last_raw=UNSAMPLED;
    seen=0U;
    single=0U;
    locked=1U;
}

static void trial_keys_update(uint32_t now, uint8_t buttons, FieldMode *mode, int8_t *requested_x) {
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
        *mode=(FieldMode)((*mode+1) % FIELD_MODE_COUNT);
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

#endif
