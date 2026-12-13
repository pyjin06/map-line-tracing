/* Compiled only for branch 42 host trials. Keep the MCU build out of this adapter. */
#include "steering42.h"

static Setup42 setup42;
static Steering42 live42;
static unsigned flags42;

#include "controller35_host.c"

SIM_EXPORT void sim_configure42(const int *p) {
    setup42=(Setup42){p[0],p[1],p[2],p[3],p[4],p[5],p[6],p[7],p[8],p[9]};
    live42=(Steering42){0};
    flags42=0;
}

SIM_EXPORT unsigned sim_steer_flags42(void) { return flags42; }

SIM_EXPORT int sim_calibrate42(const int32_t *counts) { return calibrate34(&calibration34,counts); }

SIM_EXPORT void sim_live_step42(uint32_t tick, unsigned ir, unsigned keys, int running,
                               const uint16_t *counts, RaceSample35 *out) {
    sim_race_step(tick,ir,keys,running,counts,out);
    if (!setup42.encoder) return;
    /* The archived telemetry adapter only exports this state for ENC/ENC-L. */
    EncoderSample34 *sample=&out->base;
    sample->healthy=trusted34(&wheel34);
    sample->reason=wheel34.reason;
    sample->last_fault=wheel34.last_fault;
    sample->faults=(int)wheel34.faults;
    sample->turn_mm=angle34(&wheel34);
    sample->distance_mm=distance34(&wheel34);
    sample->velocity=velocity34(&wheel34);
    sample->yaw=yaw34(&wheel34);
    sample->left_mm=(int)(wheel34.left_um/1000);
    sample->right_mm=(int)(wheel34.right_um/1000);
    sample->speed0=wheel34.speed[0]; sample->speed1=wheel34.speed[1];
    sample->speed2=wheel34.speed[2]; sample->speed3=wheel34.speed[3];
}
