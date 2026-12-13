#ifndef STEERING42_H
#define STEERING42_H

#include "steering35.h"

enum { C42_BASE, C42_P, C42_PD, C42_HISTORY, C42_HYBRID };
enum { B42_OFF, B42_CONSTANT, B42_DECAY, B42_EDGE };
enum { D42_OFF, D42_RATE, D42_TREND, D42_CENTER, D42_DISTANCE };
enum { S42_HOLD=1, S42_IR=2, S42_ENCODER=4, S42_FALLBACK=8, S42_CONFLICT=16 };

typedef struct {
    int method, kp, kd, floor, confirm_ms;
    int hold_kind, hold_ms, hold_peak, decay_pct, encoder;
} Setup42;

typedef struct {
    uint32_t firm_at, last_firm, center_at, diff_at, memory_at;
    int filtered, trend, firm_side, peak, memory;
    int prior_firm_pwm, encoder_origin;
    bool center, filter_ready, confirmed, edge_seen;
} Steering42;

static inline int clamp42(int x, int lo, int hi) { return x < lo ? lo : x > hi ? hi : x; }

static inline int error42(uint8_t raw) {
    static const int8_t position[16]={0,30,10,20,-10,0,0,14,-30,0,0,0,-20,0,-14,0};
    return position[raw & 15U];
}

static inline void derivative42(Steering42 *s, int error, bool clear, uint32_t now) {
    if (!clear || !s->filter_ready || now-s->diff_at>24U || (s->filtered*error<0)) {
        s->filter_ready=clear;
        s->filtered=error*8;
        s->trend=0;
        s->diff_at=now;
    } else if (now-s->diff_at>=8U) {
        int next=(s->filtered+error*8)/2;
        s->trend=clamp42((next-s->filtered)/8,-12,12);
        s->filtered=next;
        s->diff_at=now;
    }
}

static inline void evidence42(Steering42 *s, const Setup42 *p, const Encoder34 *e,
                               Reading32 reading, int error, uint8_t raw, uint32_t now) {
    bool firm=reading.kind==PAIR32 || reading.kind==EDGE32;
    bool strong=reading.kind==EDGE32;
    if (raw==0 || raw==15 || reading.kind==SPLIT32 || (reading.side && reading.side!=s->firm_side) ||
        (s->firm_side && now-s->last_firm>110U)) {
        s->firm_side=0;
        s->confirmed=false;
        s->edge_seen=false;
        s->peak=s->prior_firm_pwm=s->memory=0;
    }
    if (firm) {
        if (!s->firm_side) {
            s->firm_side=reading.side;
            s->firm_at=now;
            s->encoder_origin=angle34(e);
        }
        s->last_firm=now;
        s->edge_seen|=strong;
        if (now-s->firm_at>=(uint32_t)p->confirm_ms) s->confirmed=true;
    }
    if (raw==6 && !s->center) s->center_at=now;
    s->center=raw==6;
    derivative42(s,error,raw!=0 && raw!=15 && reading.kind!=SPLIT32,now);
}

/* Lower the inside wheel. Keeping the outside cap makes each experiment
   comparable to the same initial forward limit, including on 0110. */
static inline DriveCommand steer_output42(int side, int outside, int difference, int floor) {
    return drive32(side,clamp42(outside-difference,floor<outside ? floor : outside,outside),outside);
}

static inline DriveCommand steering42(Steering42 *s, const Setup42 *p, DriveCommand base,
                                      const Local35 *local, const Encoder34 *e, bool calibrated,
                                      uint8_t raw, uint32_t now, unsigned *flags) {
    *flags=0;
    if (!p->method && !p->hold_kind && !p->encoder) return base;
    Reading32 reading=reading32(raw);
    int error=error42(raw), side=sign34(error);
    bool encoder_ok=calibrated && trusted34(e);
    bool conflict=encoder_ok && side*yaw34(e)<-175;
    evidence42(s,p,e,reading,error,raw,now);
    if (p->encoder && (!encoder_ok || conflict)) {
        s->confirmed=false;
        s->firm_side=0;
        s->memory=s->peak=s->prior_firm_pwm=0;
        *flags=S42_FALLBACK | (conflict ? S42_CONFLICT : 0);
        return base;
    }
    if (raw==0 || raw==15 || reading.kind==SPLIT32) return base;
    int outside=base.left>base.right ? base.left : base.right;
    if (outside<=0) return base;
    bool firm=reading.kind==PAIR32 || reading.kind==EDGE32;
    int demand=abs34(base.left-base.right);
    int reverse_floor=p->floor;
    if (reverse_floor<0 && !(reading.kind==EDGE32 || (firm && s->confirmed && s->edge_seen))) reverse_floor=0;
    if (side && p->method && !(p->method==C42_HYBRID && reading.kind==EDGE32)) {
        int trend=p->method==C42_P ? 0 : p->kd*s->trend*side;
        demand=p->kp*abs34(error)+clamp42(trend,-45,75);
        if (p->method==C42_HISTORY && s->confirmed && firm) {
            if (now-s->memory_at>=8U) {
                s->memory=clamp42(s->memory+8,0,56);
                s->memory_at=now;
            }
            demand+=s->memory;
        }
        demand=clamp42(demand,16,clamp42(outside-reverse_floor,16,798));
        base=steer_output42(side,outside,demand,reverse_floor);
        *flags|=S42_IR;
    }
    if (firm) {
        s->prior_firm_pwm=demand;
        if (demand>s->peak) s->peak=demand;
    }
    if (raw==6) {
        bool enc_center=p->encoder>=D42_CENTER;
        bool hold=p->hold_kind && (p->hold_kind!=B42_EDGE || s->edge_seen);
        uint32_t age=now-s->center_at;
        bool exit=local->stage==U_EXIT || age>=(uint32_t)p->hold_ms;
        if (exit || !s->confirmed || (!hold && !enc_center)) return base;
        if (enc_center) {
            int travel=s->firm_side*(angle34(e)-s->encoder_origin);
            int rate=s->firm_side*yaw34(e);
            if (rate<70 || (p->encoder==D42_DISTANCE && (travel<4 || travel>90))) return base;
        }
        demand=clamp42((s->peak+s->prior_firm_pwm)/4,0,p->hold_peak);
        if (p->hold_kind!=B42_CONSTANT || enc_center)
            demand-=demand*p->decay_pct*(int)age/(100*p->hold_ms);
        if (demand<=0) return base;
        DriveCommand adjusted=steer_output42(s->firm_side,outside,demand,0);
        if (differs35(base,adjusted)) *flags|=S42_HOLD | (enc_center ? S42_ENCODER : 0);
        return adjusted;
    }
    if (p->encoder==D42_RATE || p->encoder==D42_TREND) {
        if (!side || !firm) return base;
        /* yaw34 is wheel speed difference in mm/s. The target is a bounded
           wheel response to IR evidence, not a body yaw estimate. */
        int target=(reading.kind==EDGE32 ? 420 : 310);
        if (p->encoder==D42_TREND) target+=clamp42(side*s->trend*13,-110,130);
        int adjust=clamp42((target-side*yaw34(e))/5,-70,65);
        int inner=side<0 ? base.left : base.right;
        int new_floor=inner<0 && firm ? (inner < -280 ? -399 : -280) : 0;
        DriveCommand adjusted=steer_output42(side,outside,clamp42(demand+adjust,22,outside-new_floor),new_floor);
        if (differs35(base,adjusted)) *flags|=S42_ENCODER;
        return adjusted;
    }
    return base;
}

#endif
