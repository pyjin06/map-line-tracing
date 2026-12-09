/* Used by C and D in the generated host copy of max_response_follow(). */
static int experiment_inner_pwm(uint8_t raw, uint32_t now) {
    enum { SOFT_INNER_PWM = 270 };
#if INNER_REVERSE_AFTER_MS > 0
    static uint8_t last_inner;
    static uint32_t inner_since;

    if (raw != 2U && raw != 4U) {
        last_inner = 0;
        return -PWM_MAX;
    }
    if (raw != last_inner) {
        last_inner = raw;
        inner_since = now;
    }
    return now - inner_since >= INNER_REVERSE_AFTER_MS ? -PWM_MAX : SOFT_INNER_PWM;
#else
    (void)now;
    return raw == 2U || raw == 4U ? SOFT_INNER_PWM : -PWM_MAX;
#endif
}
