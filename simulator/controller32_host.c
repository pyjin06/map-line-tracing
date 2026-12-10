#include <stdint.h>

/* 05 keeps its exact steering body. These are the only two speed knobs
 * referenced by the source adapter, and have their original default values. */
static int sim05_straight = 355, sim05_curve = 330;

#include "controller_host.c"

SIM_EXPORT void sim_configure(const int *values) {
#ifdef SIM_05
    sim05_straight = values[7];
    sim05_curve = values[8];
#else
    sim32_params = (Tuning32){
        values[0], values[1], values[2], values[3], values[4],
        values[5], values[6], values[7], values[8],
    };
#endif
}
