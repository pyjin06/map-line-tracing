#ifndef FIELD_TRIAL_H
#define FIELD_TRIAL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { TRIAL_A, TRIAL_B, TRIAL_BC, TRIAL_BD2, TRIAL_BD4, TRIAL_BD6, TRIAL_MODE_COUNT } TrialMode;
enum { TRIAL_SPEED_COUNT = 3, TRIAL_DEBOUNCE_MS = 40, TRIAL_LONG_MS = 800 };
enum { TRIAL_KEY2 = 1, TRIAL_KEY3 = 2, TRIAL_BOTH_KEYS = 3 };
enum { LED_RED = 4, LED_GREEN = 8, LED_BLUE = 16 };
#define LED_PURPLE (LED_RED | LED_BLUE)
#define LED_YELLOW (LED_RED | LED_GREEN)
#define LED_CYAN (LED_GREEN | LED_BLUE)
#define LED_WHITE (LED_RED | LED_GREEN | LED_BLUE)

typedef struct {
    TrialMode mode;
    uint8_t speed_index;
    bool corner_trim;
    bool finish_guard;
} TrialSettings;

#define TRIAL_DEFAULT { .mode = TRIAL_B }

typedef struct {
    uint32_t raw_since, pressed_at, display_since;
    uint8_t raw, stable, gesture;
    bool locked;
} TrialPanel;

static inline int trial_forward_pwm(uint8_t speed_index) {
    static const int limits[TRIAL_SPEED_COUNT] = {399, 385, 370};
    return limits[speed_index];
}

static inline void trial_lock(TrialPanel *panel) {
    panel->locked = true;
    panel->gesture = 0;
    panel->raw = UINT8_MAX;
    panel->stable = 0;
}

static inline void trial_update(TrialPanel *panel, TrialSettings *settings, uint32_t now,
                                uint8_t keys) {
    if (keys != panel->raw) {
        panel->raw = keys;
        panel->raw_since = now;
    }
    if (keys == TRIAL_BOTH_KEYS || (panel->gesture && keys && keys != panel->gesture)) {
        panel->locked = true;
        panel->gesture = 0;
    }
    if (now - panel->raw_since < TRIAL_DEBOUNCE_MS) return;
    if (panel->locked) {
        if (!keys) {
            panel->locked = false;
            panel->stable = 0;
        }
        return;
    }
    if (keys == panel->stable) return;
    panel->stable = keys;
    if (keys) {
        panel->gesture = keys;
        panel->pressed_at = panel->raw_since;
        return;
    }
    if (!panel->gesture) return;

    bool long_press = panel->raw_since - panel->pressed_at >= TRIAL_LONG_MS;
    if (panel->gesture == TRIAL_KEY2) {
        if (long_press) settings->corner_trim = !settings->corner_trim;
        else settings->mode = (TrialMode)((settings->mode + 1) % TRIAL_MODE_COUNT);
    } else {
        if (long_press) settings->finish_guard = !settings->finish_guard;
        else settings->speed_index = (settings->speed_index + 1) % TRIAL_SPEED_COUNT;
    }
    panel->gesture = 0;
    panel->display_since = now;
}

static inline int trial_display(const TrialPanel *panel, const TrialSettings *settings, uint32_t now) {
    static const int colors[TRIAL_MODE_COUNT] = {
        LED_PURPLE, LED_GREEN, LED_CYAN, LED_YELLOW, LED_BLUE, LED_WHITE
    };
    uint32_t phase = (now - panel->display_since) % 3200U;
    if (phase < 800U) return colors[settings->mode];
    if (phase >= 1000U && phase < 1800U) {
        uint32_t pulse = phase - 1000U;
        if (pulse / 240U <= settings->speed_index && pulse % 240U < 100U) return LED_WHITE;
    }
    if (phase >= 2000U && phase < 2200U) return settings->finish_guard ? LED_GREEN : LED_RED;
    if (phase >= 2400U && phase < 2600U) return settings->corner_trim ? LED_CYAN : LED_BLUE;
    return 0;
}

#endif
