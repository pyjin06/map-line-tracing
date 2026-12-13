/* Mock-only routing. All policies use the archived drive() and finish handling. */
#include "corner38.h"
#include "steering42.h"
#include "turn_commitment.h"

enum { REV_NONE, REV_PD, REV_FORWARD, REV_APPROACH, REV_EXIT, REV_COURSE };

typedef struct {
    int kind, period, kp, kd, smoothing, floor, limit, distance, style, cap, dwell;
} RevivalTune;

typedef struct {
    uint32_t now, sample_at, centered_at, firm_at;
    int error, trend, firm_side;
    bool sampled, centered, seen_corner;
} RevivalState;

static Setup42 tuning42;
static Steering42 state42;
static unsigned flag42;
static Tune38 tuning38;
static Corner38 state38;
static int use38;
static TurnSetup43 turn_tune;
static TurnState43 turn_state;
static RevivalTune experiment43;
static RevivalState response43;
static CourseEstimate34 estimate43;
static bool observe43, external43;
static int outside_left, outside_right, action43;

static int clip(int v,int lo,int hi) { return v<lo ? lo : v>hi ? hi : v; }

static void restart43(uint32_t now) {
    state42=(Steering42){0}; flag42=0;
    state38=(Corner38){0};
    reset_turn43(&turn_state);
    response43=(RevivalState){.now=now};
    course_reset34(&estimate43,now);
    action43=0;
}

static void sense43(RevivalState *s,const RevivalTune *p,uint8_t raw,uint32_t now) {
    Reading32 r=reading32(raw);
    int err=error42(raw);
    bool central=raw==6;
    if (central && !s->centered) s->centered_at=now;
    s->centered=central;
    bool firm=r.kind==EDGE32 || r.kind==PAIR32;
    if (firm && r.side!=s->firm_side) s->firm_at=now;
    s->firm_side=firm ? r.side : 0;
    if (firm) s->seen_corner=true;
    bool good=central || r.kind==EDGE32 || r.kind==PAIR32 || r.kind==INNER32;
    unsigned dt=now-s->sample_at;
    if (!good || !s->sampled || dt>64U || (err*s->error<0 && (p->style&2))) {
        s->trend=0;
        s->error=err;
        s->sample_at=now;
        s->sampled=good;
    } else if (dt>=(unsigned)p->period) {
        int difference=(err-s->error)*((p->style&2) ? 8 : (int)dt)/(int)dt;
        int smoothing=clip(p->smoothing,0,7);
        s->trend=(smoothing*s->trend+(8-smoothing)*clip(difference,-30,30))/8;
        s->error=err;
        s->sample_at=now;
    }
}

static DriveCommand cap43(DriveCommand base,int limit) {
    int outer=base.left>base.right ? base.left : base.right;
    if (outer<=limit) return base;
    int delta=outer-limit;
    if (base.left>0) base.left=clip(base.left-delta,0,399);
    if (base.right>0) base.right=clip(base.right-delta,0,399);
    return base;
}

static DriveCommand pd43(const RevivalTune *p,const RevivalState *s,DriveCommand base,Reading32 r,unsigned raw,
                         const Encoder34 *e,bool trusted,uint32_t now) {
    if ((p->style&4) && !trusted) return base;
    if ((p->style&8) && raw!=6) return base;
    int outer=base.left>base.right ? base.left : base.right;
    if (outer<=5) return base;
    int value=p->kp*error42((uint8_t)raw)/4+p->kd*s->trend/4;
    if (p->style&4) value-=clip(yaw34(e)/11,-50,50);
    if (p->style&1) {
        value=clip(value,-p->limit,p->limit)+base.left-base.right;
        if (r.side && r.side*value<0) return base;
    } else if (!raw || (r.side && value*r.side<0)) return base;
    if (!value) return drive32(0,outer,outer);
    if (raw==6 && now-s->centered_at>44U && !(p->style&1)) return base;
    int minimum=0;
    if (r.kind==EDGE32 || (r.kind==PAIR32 && now-s->firm_at>=(unsigned)p->dwell)) minimum=p->floor;
    if (p->floor>0) minimum=p->floor;
    int inner=clip(outer-abs34(value),minimum<outer?minimum:outer,outer);
    return drive32(sign34(value),inner,outer);
}

static DriveCommand forward43(const RevivalTune *p,const RevivalState *s,DriveCommand base,Reading32 r,
                              const Encoder34 *e,bool trusted,uint32_t now) {
    if (!r.side || (p->style==3 && !trusted)) return base;
    int side=r.side;
    int inner=side<0 ? base.left : base.right;
    int outer=side<0 ? base.right : base.left;
    if (outer<=0) return base;
    if (p->style==1 && r.kind==EDGE32 && now-s->firm_at>=(unsigned)p->dwell) return base;
    if (p->style==2) outer=clip(outer+p->limit,0,399);
    if (p->style==3) {
        int difference=clip(p->limit-side*yaw34(e)/4,30,330);
        inner=outer-difference;
        outer=clip((outer+inner)/2+difference/2,0,399);
    }
    return drive32(side,clip(inner,p->floor<outer?p->floor:outer,outer),outer);
}

static DriveCommand preview43(const RevivalTune *p,const RevivalState *s,DriveCommand base,
                              unsigned raw,const Encoder34 *e,bool trusted,uint32_t now) {
    if (!trusted || s->seen_corner || raw!=6 || now-s->now<150 || now-s->now>1600) return base;
    int remaining=p->distance-distance34(e);
    int lead=clip(velocity34(e),0,1350)*p->dwell/1000;
    if (remaining<=0 || remaining>lead+24) return base;
    if (p->style&1) base=cap43(base,p->cap);
    if ((p->style&2) && remaining<lead && base.left==base.right && base.left>0)
        base=drive32(-1,clip(base.left-p->limit,0,399),base.right);
    return base;
}

static DriveCommand exit43(const RevivalTune *p,const RevivalState *s,DriveCommand base,Reading32 r,
                           unsigned raw,const Encoder34 *e,bool trusted,uint32_t now) {
    if (p->style==3 && trusted && r.kind==INNER32 && s->seen_corner && r.side*yaw34(e)>p->distance) {
        int outer=r.side<0 ? base.right : base.left;
        int inner=r.side<0 ? base.left : base.right;
        return drive32(r.side,clip(inner+p->limit,-399,outer),outer);
    }
    if (raw!=6 || !s->seen_corner || !s->centered || now-s->centered_at<(unsigned)p->dwell || base.left!=base.right) return base;
    if (p->style>=2 && (!trusted || abs34(yaw34(e))>p->distance)) return base;
    int lift=p->style==1 ? clip((int)(now-s->centered_at-p->dwell)/4,0,p->limit) : p->limit;
    if (base.left>=p->cap) return base;
    int pwm=clip(base.left+lift,0,p->cap);
    return (DriveCommand){pwm,pwm,0};
}

static DriveCommand course43(const RevivalTune *p,const RevivalState *s,DriveCommand base,Reading32 r,
                             unsigned raw,const Encoder34 *e,bool trusted,uint32_t now) {
    int mm=0;
    if (p->style==0) mm=(int)(now-s->now)*p->distance/1000;
    else if (trusted && p->style==1) mm=distance34(e);
    else if (trusted && estimate43.lost==E34_KNOWN && estimate43.used_encoder && estimate43.uncertainty_mm<=p->distance)
        mm=estimate43.position_mm;
    else return base;
    bool lower=mm>=1070 && mm<1450;
    bool upper=mm>=2040 && mm<2340;
    if (upper || (lower && p->style!=3)) {
        base=cap43(base,p->cap);
        if (r.side==1 && r.kind==PAIR32 && base.right<0) base.right=clip(base.right+p->limit,-399,0);
    }
    if (p->style>=2 && mm>2920 && mm<3190 && raw==6 && abs34(yaw34(e))<130 && base.left==base.right && now-s->centered_at>95) {
        int pwm=clip(base.left+p->limit,0,399);
        base=(DriveCommand){pwm,pwm,0};
    }
    return base;
}

static DriveCommand revival43(DriveCommand base,uint8_t raw,uint32_t now,const Local35 *local,const Encoder34 *e,bool meter,
                              int last_l,int last_r,int applied_l,int applied_r) {
    action43=0;
    if (external43 && raw!=15) {
        action43=1;
        DriveCommand c={clip(outside_left,-399,399),clip(outside_right,-399,399),0};
        return experiment43.cap>0 ? cap43(c,experiment43.cap) : c;
    }
    bool trusted=meter&&trusted34(e);
    base=steering42(&state42,&tuning42,base,local,e,meter,raw,now,&flag42);
    if (turn_tune.hold_ms) {
        TurnSignals43 sig={last_l,last_r,applied_l,applied_r,angle34(e),yaw34(e),velocity34(e),0,trusted,false};
        DriveCommand output=turn43(&turn_state,&turn_tune,&sig,base,raw,now);
        if (differs35(base,output)) action43=2;
        return output;
    }
    if (!experiment43.kind) return base;
    const RevivalTune *p=&experiment43;
    sense43(&response43,p,raw,now);
    Reading32 reading=reading32(raw);
    if (raw==15 || reading.kind==LOST32 || reading.kind==SPLIT32 || reading.kind==WIDE32) return base;
    DriveCommand c=base;
    switch(p->kind) {
    case REV_PD: c=pd43(p,&response43,base,reading,raw,e,trusted,now); break;
    case REV_FORWARD: c=forward43(p,&response43,base,reading,e,trusted,now); break;
    case REV_APPROACH: c=preview43(p,&response43,base,raw,e,trusted,now); break;
    case REV_EXIT: c=exit43(p,&response43,base,reading,raw,e,trusted,now); break;
    case REV_COURSE: c=course43(p,&response43,base,reading,raw,e,trusted,now); break;
    }
    if (differs35(base,c)) action43=2+p->kind;
    return c;
}

#include "controller35_host.c"

typedef struct { RaceSample35 base; int action, derivative, encoder_trusted, differential, estimated_mm, estimated_phase; } RevivalSample;

SIM_EXPORT void sim_revival_setup(const int *a,const int *b,const int *c,const int *d) {
    tuning42=(Setup42){a[0],a[1],a[2],a[3],a[4],a[5],a[6],a[7],a[8],a[9]};
    tuning38=(Tune38){b[0],b[1],b[2],b[3],b[4],b[5],b[6],b[7],b[8]};
    use38=b[9];
    turn_tune=(TurnSetup43){c[0],c[1],c[2],c[3],c[4],c[5],c[6],c[7],c[8],c[9],c[10],c[11],c[12]};
    experiment43=(RevivalTune){d[0],d[1],d[2],d[3],d[4],d[5],d[6],d[7],d[8],d[9],d[10]};
    observe43=true; external43=false;
}

SIM_EXPORT int sim_revival_meter(const int32_t *v) { return calibrate34(&calibration34,v); }

SIM_EXPORT void sim_revival_override(int enabled,int left,int right) {
    external43=enabled!=0; outside_left=left; outside_right=right;
}

SIM_EXPORT void sim_revival_step(uint32_t ms,unsigned ir,unsigned key,int run,const uint16_t *counts,RevivalSample *out) {
    sim_race_step(ms,ir,key,run,counts,&out->base);
    out->action=mock_running ? action43 : 0;
    out->derivative=response43.trend;
    out->encoder_trusted=calibrated34(&calibration34)&&trusted34(&wheel34);
    out->differential=yaw34(&wheel34);
    out->estimated_mm=experiment43.kind==REV_COURSE ? estimate43.position_mm : distance34(&wheel34);
    out->estimated_phase=estimate43.phase;
}
