#include "controller35_host.c"

SIM_EXPORT void sim_configure38(const int *v) {
    tune38=(Tune38){v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]};
}

SIM_EXPORT int sim_calibrate38(const int32_t *counts) {
    return calibrate34(&calibration34,counts);
}

// The optimizer may read diagnostic flags. The controller receives no
// simulator pose, distance along the track, or expected corner event.
SIM_EXPORT unsigned sim_entry38(void) { return entry38.applied; }
