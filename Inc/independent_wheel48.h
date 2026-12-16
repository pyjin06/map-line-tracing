#ifndef INDEPENDENT_WHEEL48_H
#define INDEPENDENT_WHEEL48_H

#include "course_control.h"

/* PWM channel pairs (micro-9, p. 7). Verify axle positions on the actual car.
 * The defaults follow the earlier SAFE05 wiring assumption. */
#ifndef LEFT48_FRONT_IS_12
#define LEFT48_FRONT_IS_12 1
#endif
#ifndef RIGHT48_FRONT_IS_12
#define RIGHT48_FRONT_IS_12 1
#endif
#if (LEFT48_FRONT_IS_12 != 0 && LEFT48_FRONT_IS_12 != 1) || \
    (RIGHT48_FRONT_IS_12 != 0 && RIGHT48_FRONT_IS_12 != 1)
#error Front pair selectors must be 0 or 1
#endif

enum {
    M1_48, M2_48, M3_48, M4_48, MOTOR48_COUNT,
    LEFT_FRONT48 = LEFT48_FRONT_IS_12 ? M1_48 : M2_48,
    LEFT_REAR48 = LEFT48_FRONT_IS_12 ? M2_48 : M1_48,
    RIGHT_FRONT48 = RIGHT48_FRONT_IS_12 ? M3_48 : M4_48,
    RIGHT_REAR48 = RIGHT48_FRONT_IS_12 ? M4_48 : M3_48,
    PROBE48_PWM = 160, PROBE48_MS = 300
};

typedef struct { int pwm[MOTOR48_COUNT]; } WheelDrive48;
typedef struct { int16_t front, rear; } InnerPwm48;

static const InnerPwm48 profiles48[] = {
    [0] = {-PWM_MAX, -PWM_MAX},
    [1] = {-PWM_MAX, 0},
    [2] = {0, -PWM_MAX},
    [3] = {-PWM_MAX, -200},
    [4] = {-200, -PWM_MAX},
    [5] = {-PWM_MAX, 100},
    [6] = {100, -PWM_MAX},
};
enum { MODE48_COUNT = sizeof(profiles48) / sizeof(profiles48[0]) };

static inline WheelDrive48 paired48(int left, int right) {
    return (WheelDrive48){.pwm = {left, left, right, right}};
}

static inline int mean_side48(WheelDrive48 drive, unsigned first) {
    return (drive.pwm[first] + drive.pwm[first + 1U]) / 2;
}

static inline bool split_turn48(WheelDrive48 *request, unsigned mode, const Course *course,
                                 bool upper_hold, uint8_t raw, DriveCommand bc) {
    if (!mode || mode >= MODE48_COUNT || upper_hold || course->fault != COURSE_OK ||
        course->phase == UPPER_ENTRY || course->phase == UPPER_U ||
        course->phase == SENSOR_ONLY) return false;

    CourseCue cue = course_cue(raw);
    const InnerPwm48 *p = &profiles48[mode];
    if (cue == FIRM_LEFT && bc.left == -PWM_MAX && bc.right == PWM_MAX) {
        *request = paired48(bc.left, bc.right);
        request->pwm[LEFT_FRONT48] = p->front;
        request->pwm[LEFT_REAR48] = p->rear;
        return true;
    }
    if (cue == FIRM_RIGHT && bc.left == PWM_MAX && bc.right == -PWM_MAX) {
        *request = paired48(bc.left, bc.right);
        request->pwm[RIGHT_FRONT48] = p->front;
        request->pwm[RIGHT_REAR48] = p->rear;
        return true;
    }
    return false;
}

#endif
