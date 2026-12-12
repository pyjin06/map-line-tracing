#ifndef CORNER38_H
#define CORNER38_H

#include "steering35.h"

enum { NO_START38, LAUNCH38, TIME38, ODOM38 };
enum { EARLY_BRAKE38=1, EARLY_TURN38=2, EARLY_CONFIRM38=4, SETTLE38=8 };
enum { ENTRY_CAP38=1, ENTRY_ODOM38=2, TREND_CAP38=4, TREND_TURN38=8,
       TREND_CONFIRM38=16, TREND_SETTLE38=32, RECOVERY38=64, LAUNCH_BOOST38=128 };

typedef struct {
    int high, low, middle, confirm_ms, recovery_pwm;
    int first, start_limit, start_cap, trend;
} Tune38;

typedef struct {
    uint32_t sampled_at, reading_at, depart_at;
    int8_t previous_error, slope;
    uint8_t raw;
    bool tracking, launch_done, trusted_seen, launch_ready, depart_timer;
    unsigned applied;
} Corner38;

static inline int error38(uint8_t raw) {
    static const int8_t errors[16]={0,48,16,32,-16,0,0,0,-48,0,0,0,-32,0,0,0};
    return errors[raw & 15U];
}

static inline void trend38(Corner38 *s, Reading32 r, uint8_t raw, uint32_t now) {
    if (raw!=s->raw || !s->tracking) {
        s->raw=raw;
        s->reading_at=now;
    }
    if (raw==15U || r.kind==WIDE32 || r.kind==SPLIT32 || r.kind==LOST32) {
        s->tracking=false;
        s->slope=0;
        return;
    }
    int error=error38(raw);
    uint32_t dt=now-s->sampled_at;
    if (!s->tracking || dt>16U) {
        s->tracking=true;
        s->sampled_at=now;
        s->previous_error=(int8_t)error;
        s->slope=0;
    } else if (dt>=8U) {
        int rate=(error-s->previous_error)*8/(int)dt;
        if (rate>32) rate=32;
        if (rate< -32) rate= -32;
        // Never reuse a derivative from the other half of an S.
        if (error*s->previous_error<0) s->slope=0;
        else s->slope=(int8_t)((s->slope+rate)/2);
        s->previous_error=(int8_t)error;
        s->sampled_at=now;
    }
}

static inline bool departure38(Corner38 *s, const Tune38 *p, const Encoder34 *e,
                               bool calibrated, Reading32 r, uint8_t raw, uint32_t elapsed, bool *brake) {
    if (!p->first || s->launch_done) return false;
    if (elapsed>=1450U || (!s->launch_ready && elapsed>=420U) ||
        (p->first==ODOM38 && !calibrated)) {
        s->launch_done=true;
        return false;
    }
    if (!s->launch_ready) {
        // The starting stripe can generate wide and split patterns as it
        // leaves the sensors. First establish a sustained centered reading.
        if (raw!=6U) {
            s->depart_timer=false;
            return false;
        }
        if (!s->depart_timer) s->depart_at=elapsed;
        s->depart_timer=true;
        if (elapsed-s->depart_at<32U) return false;
        s->launch_ready=true;
        s->depart_timer=false;
    }
    if (raw!=6U && r.kind!=INNER32) {
        if (!s->depart_timer) s->depart_at=elapsed;
        s->depart_timer=true;
        if (elapsed-s->depart_at>=12U) s->launch_done=true;
        return false;
    }
    s->depart_timer=false;
    if (p->first==ODOM38) {
        if ((!trusted34(e) && (s->trusted_seen || elapsed>160U)) ||
            (trusted34(e) && (distance34(e)<0 || distance34(e)>625 || abs34(angle34(e))>85))) {
            s->launch_done=true;
            return false;
        }
        if (!trusted34(e)) return false;
        s->trusted_seen=true;
        int forward=velocity34(e);
        int lead=forward>0 ? forward*65/1000 : 0;
        *brake=distance34(e)+lead>=p->start_limit;
    } else {
        *brake=p->first==TIME38 && elapsed>=(uint32_t)p->start_limit;
    }
    return true;
}

static inline int *inner38(DriveCommand *c) { return c->side<0 ? &c->left : &c->right; }

static inline DriveCommand corner38(Corner38 *s, Local35 *local, AdaptiveState33 *pace, const Hybrid35 *base,
                                   const Tune38 *p, const Encoder34 *wheel, bool calibrated,
                                   uint8_t raw, uint32_t now, uint32_t started, unsigned *action) {
    Hybrid35 profile=*base;
    profile.pace.high=p->high;
    profile.pace.low=p->low;
    profile.pace.middle=p->middle;
    profile.confirm_ms=p->confirm_ms;
    s->applied=0;
    Reading32 r=reading32(raw);
    bool brake=false;
    bool launching=departure38(s,p,wheel,calibrated,r,raw,now-started,&brake);
    if (launching && !brake && raw==6U) {
        profile.pace.high=399;
        profile.pace.ramp_step=18;
    }
    // The adaptive state must not carry a launch-only cap past the first turn.
    if (pace->output_cap>profile.pace.high) pace->output_cap=profile.pace.high;
    if (p->trend) trend38(s,r,raw,now);
    bool clear=s->tracking && now-s->reading_at>=4U && error38(raw)!=0;
    int outward=clear ? r.side*s->slope : 0;
    bool firm=r.kind==PAIR32 || r.kind==EDGE32;
    if ((p->trend&EARLY_CONFIRM38) && firm && outward>=6 && profile.confirm_ms>4) {
        profile.confirm_ms=4;
        s->applied|=TREND_CONFIRM38;
    }
    DriveCommand c=hybrid35(local,pace,&profile,raw,now,action);
    if (launching && !brake && raw==6U && c.left>p->high) s->applied|=LAUNCH_BOOST38;
    if (launching && brake) {
        DriveCommand reduced=cap32(c,p->start_cap);
        if (differs35(reduced,c)) s->applied|=ENTRY_CAP38 | (p->first==ODOM38 ? ENTRY_ODOM38 : 0);
        c=reduced;
    }
    if ((p->trend&EARLY_BRAKE38) && outward>=6) {
        // Keep the sensed steering direction and keep inside PWM <= outside PWM.
        DriveCommand reduced=cap32(c,285);
        if (differs35(c,reduced)) s->applied|=TREND_CAP38;
        c=reduced;
    }
    if (clear && c.side==r.side) {
        int *inner=inner38(&c);
        if ((p->trend&EARLY_TURN38) && outward>=6 && *inner>0) {
            *inner=*inner>45 ? *inner-45 : 0;
            s->applied|=TREND_TURN38;
        }
        if ((p->trend&SETTLE38) && outward<=-6 && r.kind==PAIR32 && *inner<0) {
            *inner/=2;
            s->applied|=TREND_SETTLE38;
        }
    }
    if (p->recovery_pwm && !raw && c.side && *inner38(&c)<0) {
        *inner38(&c)=p->recovery_pwm;
        s->applied|=RECOVERY38;
    }
    return c;
}

#endif
