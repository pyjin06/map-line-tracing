/* Candidate B replaces only safe_side() in the generated host source. */
static int safe_side(int target, int *applied, uint32_t *ready) {
    typedef struct {
        int last_sign;
        uint32_t off_since;
        uint8_t powered;
    } MotorHistory;
    static MotorHistory history[2];
    MotorHistory *motor = &history[applied == &applied_right];
    uint32_t now = HAL_GetTick();
    int sign = (target > 0) - (target < 0);
    (void)ready;

    if (sign && (motor->last_sign == 0 || sign == motor->last_sign ||
                 (!motor->powered && now - motor->off_since >= 10U))) {
        motor->last_sign = sign;
        motor->powered = 1;
        *applied = target;
        return target;
    }

    if (motor->powered) {
        motor->off_since = now;
        motor->powered = 0;
    }
    *applied = 0;
    return 0;
}
