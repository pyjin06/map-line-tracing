/* Research adapter. No MCU source includes this file. */
#include "turn43/steering.h"

static TurnSetup43 tuning43;
static TurnState43 turn_state43;
static CourseEstimate34 turn_course43;
static DriveCommand before_turn43;
static bool observe_turn_counters43;

static DriveCommand overlay_turn43(DriveCommand base,uint8_t raw,uint32_t now,const Encoder34 *w,
        bool calibrated,int req_l,int req_r,int ap_l,int ap_r) {
    before_turn43=base;
    bool trusted=calibrated&&trusted34(w);
    TurnSignals43 s={req_l,req_r,ap_l,ap_r,angle34(w),yaw34(w),velocity34(w),turn_course43.phase,trusted,
                     trusted&&turn_course43.used_encoder&&turn_course43.lost==E34_KNOWN&&turn_course43.uncertainty_mm<=220};
    return turn43(&turn_state43,&tuning43,&s,base,raw,now);
}

#include "controller42_host.c"

typedef struct {
    RaceSample35 archived;
    int state, side, flags, actual_turn_ms, angle_mm, target_mm, enc_phase, enc_phase_trusted, base_left, base_right;
    int prior_flags;
} TurnSample43;

SIM_EXPORT void sim_turn_setup43(const TurnSetup43 *p,int watch) {
    tuning43=*p;
    observe_turn_counters43=watch!=0;
    reset_turn43(&turn_state43);
}

SIM_EXPORT void sim_turn_step43(uint32_t tick,unsigned ir,unsigned keys,int running,
                               const uint16_t *counts,TurnSample43 *out) {
    sim_race_step(tick,ir,keys,running,counts,&out->archived);
    EncoderSample34 *e=&out->archived.base;
    if (observe_turn_counters43) {
        e->healthy=calibrated34(&calibration34)&&trusted34(&wheel34);
        e->reason=wheel34.reason;
        e->last_fault=wheel34.last_fault;
        e->faults=(int)wheel34.faults;
        e->velocity=velocity34(&wheel34);
        e->yaw=yaw34(&wheel34);
        e->distance_mm=distance34(&wheel34);
        e->turn_mm=angle34(&wheel34);
        e->speed0=wheel34.speed[0]; e->speed1=wheel34.speed[1];
        e->speed2=wheel34.speed[2]; e->speed3=wheel34.speed[3];
    }
    bool stopped=!mock_running;
    out->state=stopped ? T43_TRACK : turn_state43.phase;
    out->side=stopped ? 0 : turn_state43.side;
    out->flags=stopped ? 0 : turn_state43.flags;
    out->actual_turn_ms=turn_state43.used_ms;
    out->angle_mm=turn_state43.relative_mm;
    out->target_mm=turn_state43.target_mm;
    out->enc_phase=turn_course43.phase;
    out->enc_phase_trusted=!stopped&&turn_course43.used_encoder&&turn_course43.lost==E34_KNOWN&&turn_course43.uncertainty_mm<=220&&e->healthy;
    out->base_left=before_turn43.left; out->base_right=before_turn43.right;
    out->prior_flags=!stopped && run_settings.mode==F35_U ? (int)flags42 : 0;
}
