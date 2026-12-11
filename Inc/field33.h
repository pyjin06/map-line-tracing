#ifndef FIELD33_H
#define FIELD33_H

#include "adaptive33.h"
#include "diag33.h"
#include "tuning33.h"

typedef enum { F33_BC300,F33_BC399,F33_TREND,F33_MAP_U,F33_ADAPTIVE,F34_AC,F34_ABC,F34_ENC,
               F35_U,F35_U_ENC,F33_COUNT } Mode33;
typedef struct { Mode33 mode; CourseFinish finish; } Settings33;

static const Tuning32 base33[] = {
    {.cap=300,.inner=270,.edge=-399,.confirm_ms=8},
    {.cap=399,.inner=270,.edge=-399,.confirm_ms=8},
    {.strategy=2,.cap=370,.inner=275,.middle=-100,.edge=-399,.confirm_ms=12},
    {.cap=399,.inner=270,.edge=-399,.confirm_ms=8,.course_evidence=1},
    {.cap=399,.inner=270,.edge=-399,.confirm_ms=8},
};

static inline int mode_color33(Mode33 mode) {
    static const int colors[]={LED_GREEN,LED_PURPLE,LED_YELLOW,LED_BLUE,LED_CYAN,LED_WHITE,LED_RED,LED_BLUE,
                               LED_YELLOW,LED_CYAN};
    return colors[mode];
}

#endif
