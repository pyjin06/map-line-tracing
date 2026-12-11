#include "controller33_host.c"

typedef struct {
    Sample base;
    int healthy, reason, last_fault, faults, lost, recoveries, uncertainty_mm, calibrated;
    int distance_mm, turn_mm, estimate_mm, velocity, yaw, left_mm, right_mm;
    int speed0, speed1, speed2, speed3, count0, count1, count2, count3;
    int bench_active, bench_rejected, bench0, bench1, bench2, bench3;
} EncoderSample34;

#ifdef OPTIMIZE34
SIM_EXPORT void sim_configure34(const int *p) {
    encoder_profile34=(CourseTuning34){p[0],p[1],p[2],p[3],p[4],p[5],p[6]};
}
#endif

SIM_EXPORT void sim_encoder_step(uint32_t ms, unsigned ir, unsigned keys, int running,
                                 const uint16_t *counts, EncoderSample34 *out) {
    htim2.counter=counts[0]; htim3.counter=counts[1];
    htim4.counter=counts[2]; htim5.counter=counts[3];
    sim_panel_step(ms,ir,keys,running,&out->base);
    out->calibrated=calibrated34(&calibration34);
    out->bench_active=encoder_service34.active;
    out->bench_rejected=encoder_service34.rejected;
    out->bench0=encoder_service34.delta[0]; out->bench1=encoder_service34.delta[1];
    out->bench2=encoder_service34.delta[2]; out->bench3=encoder_service34.delta[3];
    if (run_settings.mode==F34_ENC) {
        out->base.phase=estimator34.phase;
        out->base.u_stage=estimator34.stage;
        out->base.action=(int)encoder_action34;
        out->base.fault=estimator34.lost;
    }
#ifdef FIELD35_HOST
    if (!encoder_mode35(run_settings.mode)) return;
#else
    if (run_settings.mode!=F34_ENC) return;
#endif
    out->healthy=trusted34(&wheel34);
    out->reason=wheel34.reason;
    out->last_fault=wheel34.last_fault;
    out->faults=(int)wheel34.faults;
    out->lost=estimator34.lost;
    out->recoveries=estimator34.recoveries;
    out->uncertainty_mm=estimator34.uncertainty_mm;
    out->distance_mm=distance34(&wheel34);
    out->turn_mm=angle34(&wheel34);
    out->estimate_mm=estimator34.position_mm;
    out->velocity=velocity34(&wheel34);
    out->yaw=yaw34(&wheel34);
    out->left_mm=(int)(wheel34.left_um/1000);
    out->right_mm=(int)(wheel34.right_um/1000);
    out->speed0=wheel34.speed[0]; out->speed1=wheel34.speed[1];
    out->speed2=wheel34.speed[2]; out->speed3=wheel34.speed[3];
    out->count0=wheel34.total[0]; out->count1=wheel34.total[1];
    out->count2=wheel34.total[2]; out->count3=wheel34.total[3];
}
