#ifndef TRIAL_KEYS_H
#define TRIAL_KEYS_H

#include <stdint.h>

typedef enum {
    FIELD_SENSOR=10,
    FIELD_PROGRESSIVE=11,
    FIELD_EXIT=13
} FieldMode;

/* Idle polling: bit 0 = KEY2, bit 1 = KEY3; a set bit means pressed.
   A single KEY2 cycles X and KEY3 resets X on debounced release.
   A continuous 800 ms chord selects the next mode once. Any chord
   suppresses the single-key action until both buttons are released. */
void trial_keys_update(uint32_t now, uint8_t buttons, FieldMode *mode, int8_t *requested_x);

/* Call at race start to discard a partial gesture. Once idle, both keys
   must be released for the debounce interval before accepting input. */
void trial_keys_lock(void);

#endif
