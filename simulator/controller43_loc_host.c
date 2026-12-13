/* Mock-only observation and command hooks, downstream of archived IR steering and finish. */
#include "steering42.h"

static Setup42 setup42;
static Steering42 live42;
static unsigned flags42;
static CourseEstimate34 shadow_course43;
static bool watch43;
static int oracle43_on, oracle43_l, oracle43_r, cap43, steer43, region43;
static unsigned change43;

static DriveCommand assist43(DriveCommand c,uint8_t raw) {
    change43=0;
    if (oracle43_on) {
        if (c.left!=oracle43_l||c.right!=oracle43_r) change43=1;
        return (DriveCommand){oracle43_l,oracle43_r,0};
    }
    Reading32 reading=reading32(raw);
    if (raw==15||reading.kind==LOST32||reading.kind==SPLIT32||reading.kind==WIDE32) return c;
    int max=c.left>c.right ? c.left : c.right;
    if (cap43>=0 && max>cap43) {
        int reduction=max-cap43;
        if (c.left>0) c.left=c.left>reduction ? c.left-reduction : 0;
        if (c.right>0) c.right=c.right>reduction ? c.right-reduction : 0;
        change43|=2;
    }
    if (raw==6 && steer43 && c.left==c.right && c.left>0) {
        int magnitude=abs34(steer43), outer=c.left;
        if (magnitude>outer) magnitude=outer;
        c=drive32(steer43>0 ? 1 : -1,outer-magnitude,outer);
        change43|=4;
    }
    if (region43 && (reading.kind==PAIR32||reading.kind==EDGE32) && reading.side==sign34(region43)) {
        int *inner=reading.side<0 ? &c.left : &c.right;
        int restore=abs34(region43);
        if (*inner<0) {
            *inner=*inner+restore<0 ? *inner+restore : 0;
            change43|=8;
        }
    }
    return c;
}

#include "controller35_host.c"

typedef struct {
    RaceSample35 base;
    int old_s_mm, uncertainty_mm, raw_mm, old_phase, old_lost, trusted, changed;
} LocRaceSample43;

SIM_EXPORT void sim_loc_config43(const int *v,int watch) {
    setup42=(Setup42){v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9]};
    watch43=watch!=0;
    oracle43_on=steer43=region43=0;
    cap43=-1;
}

SIM_EXPORT int sim_loc_calibrate43(const int32_t *counts) { return calibrate34(&calibration34,counts); }

SIM_EXPORT void sim_loc_override43(int enabled,int left,int right,int cap,int steer,int region) {
    oracle43_on=enabled; oracle43_l=left; oracle43_r=right; cap43=cap; steer43=steer; region43=region;
}

SIM_EXPORT void sim_loc_step43(uint32_t tick,unsigned ir,unsigned keys,int running,const uint16_t *counts,LocRaceSample43 *out) {
    sim_race_step(tick,ir,keys,running,counts,&out->base);
    out->old_s_mm=shadow_course43.position_mm;
    out->uncertainty_mm=shadow_course43.uncertainty_mm;
    out->raw_mm=distance34(&wheel34);
    out->old_phase=shadow_course43.phase;
    out->old_lost=shadow_course43.lost;
    out->trusted=calibrated34(&calibration34)&&trusted34(&wheel34);
    out->changed=mock_running ? (int)change43 : 0;
}
