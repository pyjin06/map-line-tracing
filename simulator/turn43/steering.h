#ifndef TURN43_STEERING_H
#define TURN43_STEERING_H

#include "steering35.h"

typedef enum { T43_TRACK, T43_COMMIT, T43_ROTATE, T43_REACQUIRE, T43_EXIT } Phase43;
enum { T43_IR, T43_REQUEST, T43_APPLIED, T43_ENCODER };
enum { T43_LOST=1, T43_CENTER=2, T43_OPPOSITE=4, T43_ALL=8, T43_SPLIT=16 };
enum { T43_NO_BREAK, T43_PERSIST, T43_STRONG, T43_SEQUENCE };
enum { T43_TIME, T43_DISTANCE, T43_RATE_WINDOW, T43_JOINT, T43_ANTICIPATE };
enum { T43_CAPTURE, T43_REVERSE, T43_TAPER, T43_FORWARD_FIRST, T43_RATE, T43_READ, T43_RELEASE };
enum { T43_CHANGED=1, T43_ENC_FALLBACK=2, T43_OPP_RELEASE=4, T43_TIMEOUT=8,
       T43_COURSE=16, T43_EXIT_BLEND=32, T43_PROTECTED_PREVIOUS=64, T43_REACQUIRED=128 };

typedef struct {
    int start, hold_ms, mask, break_rule, opposite_ms, release, distance_mm;
    int state_machine, confirm_ms, center_ms, maximum_ms, profile, course;
} TurnSetup43;

typedef struct {
    int requested_left, requested_right, applied_left, applied_right;
    int diff_mm, rate_mm_s, forward_mm_s;
    int course_phase;
    bool trusted, course_known;
} TurnSignals43;

typedef struct {
    Phase43 phase;
    int side, edge, inner, outer;
    int relative_mm, peak_rate, origin, used_ms, target_mm, effective_hold;
    uint32_t tick, first_at, start_at, center_at, opposite_at, exit_at, last_firm_at;
    bool centered, opposite, disarmed, applied, encoder_live;
    uint8_t flags;
} TurnState43;

static inline int clamp43(int v, int lo, int hi) { return v<lo ? lo : v>hi ? hi : v; }

static inline void reset_turn43(TurnState43 *s) { *s=(TurnState43){0}; }

static inline void release43(TurnState43 *s, uint8_t flag) {
    s->phase=T43_TRACK;
    s->side=0;
    s->disarmed=true;
    s->flags|=flag;
}

static inline void begin43(TurnState43 *s, int side, uint32_t now, const TurnSetup43 *p,
                          const TurnSignals43 *sig) {
    reset_turn43(s);
    s->phase=T43_COMMIT;
    s->side=side;
    s->tick=s->first_at=s->last_firm_at=now;
    s->effective_hold=p->hold_ms;
    s->target_mm=p->distance_mm;
    s->origin=sig->diff_mm;
    s->encoder_live=sig->trusted;
    s->outer=301;
    s->inner=0;
    if (p->course && sig->course_known) {
        /* These preferences can only narrow a live IR-confirmed turn. */
        if (sig->course_phase==UPPER_U && side==1) {
            s->effective_hold=clamp43(p->hold_ms*3/4,1,p->hold_ms);
            s->target_mm=p->distance_mm*4/5;
        } else if (sig->course_phase==LOWER_U && side==1) {
            s->effective_hold=p->hold_ms;
        } else if (side<0 && (sig->course_phase==BOTTOM_LEFTS || sig->course_phase==UPPER_ENTRY ||
                   sig->course_phase==TOP_LEFTS || sig->course_phase==DEPART)) {
            s->effective_hold=clamp43(p->hold_ms/2,1,p->hold_ms);
            s->target_mm=p->distance_mm/2;
        }
    }
}

static inline bool applied43(const TurnSignals43 *sig, int side, bool *blocked) {
    *blocked=(sig->requested_left && !sig->applied_left) || (sig->requested_right && !sig->applied_right);
    return !*blocked && side*(sig->applied_left-sig->applied_right)>=120;
}

static inline DriveCommand turn_output43(const TurnState43 *s,const TurnSetup43 *p,const TurnSignals43 *sig,
                                        Reading32 r, DriveCommand base, uint32_t age, uint32_t now) {
    int outer=s->outer, inner=s->inner;
    int span=s->effective_hold>0 ? s->effective_hold : 1;
    int ratio=clamp43((int)age,0,span)*100/span;
    int rate=s->side*sig->rate_mm_s;
    switch (p->profile) {
    case T43_REVERSE: inner=-160; break;
    case T43_TAPER: inner=inner+(outer-inner-55)*ratio/100; break;
    case T43_FORWARD_FIRST: inner=age<12U ? 95 : -170; break;
    case T43_RATE:
        if (s->encoder_live) inner+=clamp43((rate-390)/5,-55,80);
        break;
    case T43_READ:
        if (r.side==s->side && r.kind==EDGE32) inner=-200;
        else if (r.side==s->side && r.kind==PAIR32) inner=-75;
        else inner=outer-(r.kind==LOST32 ? 150 : 85);
        break;
    case T43_RELEASE: inner=inner+(outer-inner-45)*ratio*ratio/10000; break;
    default: break;
    }
    if (p->release==T43_ANTICIPATE && s->encoder_live && rate>170 && s->relative_mm+rate/45>=s->target_mm)
        inner=clamp43(inner,outer-105,outer-45);
    if (s->phase==T43_EXIT) {
        int exit=(int)(now-s->exit_at);
        inner+=(outer-inner)*clamp43(exit,0,16)/16;
        int maximum=base.left>base.right ? base.left : base.right;
        if (outer>maximum) outer=maximum;
    }
    outer=clamp43(outer,0,399);
    return drive32(s->side,clamp43(inner,-399,outer),outer);
}

/* Overlay on the independently evaluated, raw-IR U-TURN command. No caller
   provides truth position, ground-truth yaw, track sector or altered IR. */
static inline DriveCommand turn43(TurnState43 *s,const TurnSetup43 *p,const TurnSignals43 *sig,
                                 DriveCommand base,uint8_t raw,uint32_t now) {
    s->flags=0;
    if (p->hold_ms<=0 || raw==15U) {
        if (raw==15U) reset_turn43(s);
        return base;
    }
    Reading32 reading=reading32(raw);
    bool firm=reading.kind==PAIR32||reading.kind==EDGE32;
    if (s->phase==T43_TRACK) {
        if (!firm) s->disarmed=false;
        if (!firm||s->disarmed) return base;
        begin43(s,reading.side,now,p,sig);
    }
    unsigned dt=now-s->tick;
    s->tick=now;
    bool matches=firm&&reading.side==s->side;
    bool opposite=reading.side==-s->side&&reading.kind!=SPLIT32;
    if (opposite && !s->opposite) s->opposite_at=now;
    s->opposite=opposite;
    if (raw==6U && !s->centered) s->center_at=now;
    s->centered=raw==6U;
    if (matches) {
        s->last_firm_at=now;
        s->edge|=reading.kind==EDGE32;
        if (base.side==s->side && (!(p->mask&T43_ALL)||s->phase==T43_COMMIT)) {
            s->inner=s->side<0 ? base.left : base.right;
            s->outer=s->side<0 ? base.right : base.left;
        }
    }
    bool course_override=p->course && (s->effective_hold!=p->hold_ms || s->target_mm!=p->distance_mm);
    if (course_override) s->flags|=T43_COURSE;
    bool blocked=false;
    bool actual=applied43(sig,s->side,&blocked);
    if (blocked) s->flags|=T43_PROTECTED_PREVIOUS;
    if (s->applied && actual && dt<=10U) s->used_ms+=(int)dt;
    s->applied=actual;
    bool needs_encoder=p->release!=T43_TIME||p->start==T43_ENCODER||p->profile==T43_RATE;
    if (s->encoder_live && !sig->trusted) s->encoder_live=false;
    if (needs_encoder&&!s->encoder_live) s->flags|=T43_ENC_FALLBACK;
    int rate=s->side*sig->rate_mm_s;
    if (s->encoder_live) {
        s->relative_mm=s->side*(sig->diff_mm-s->origin);
        if (rate>s->peak_rate) s->peak_rate=rate;
    }
    if (s->phase==T43_COMMIT) {
        if ((!matches && !s->edge && p->confirm_ms && now-s->first_at<(uint32_t)p->confirm_ms) ||
            opposite || now-s->first_at>70U) {
            release43(s,opposite ? T43_OPP_RELEASE : 0);
            return base;
        }
        int request=s->side*(base.left-base.right);
        bool ready=p->start==T43_IR || (p->start==T43_REQUEST&&request>=120) ||
                   ((p->start==T43_APPLIED||(p->start==T43_ENCODER&&!s->encoder_live))&&actual) ||
                   (p->start==T43_ENCODER&&s->encoder_live&&rate>=160&&s->relative_mm>=2);
        if (!ready || now-s->first_at<(uint32_t)p->confirm_ms) return base;
        s->phase=T43_ROTATE;
        s->start_at=p->start==T43_IR ? s->first_at : now;
        s->used_ms=0;
        if (s->encoder_live && p->start!=T43_IR) {
            s->origin=sig->diff_mm;
            s->relative_mm=0;
        }
    }
    unsigned wall=now-s->start_at;
    unsigned age=p->start==T43_APPLIED || (p->start==T43_ENCODER&&!s->encoder_live) ? (unsigned)s->used_ms : wall;
    if (now-s->first_at>=(uint32_t)p->maximum_ms || (raw==0U && now-s->last_firm_at>36U)) {
        release43(s,T43_TIMEOUT);
        return base;
    }
    bool firm_opposite=opposite&&(reading.kind==EDGE32||reading.kind==PAIR32);
    bool timed_opposite=opposite && p->break_rule && now-s->opposite_at>=(uint32_t)p->opposite_ms;
    bool sequential_opposite=(p->break_rule==T43_SEQUENCE && firm_opposite && now-s->last_firm_at>=10U &&
                             (reading.kind==EDGE32 || now-s->opposite_at>=4U));
    if (timed_opposite || (p->break_rule==T43_STRONG && firm_opposite) || sequential_opposite) {
        release43(s,T43_OPP_RELEASE);
        return base;
    }
    int hold=s->effective_hold;
    if (p->release==T43_RATE_WINDOW && s->encoder_live && rate>=80)
        hold=clamp43(hold+(420-clamp43(rate,80,850))/18,8,hold+24);
    bool enough=age>=(uint32_t)hold;
    unsigned centered_for=s->centered ? now-s->center_at : 0;
    bool center_ok=s->centered&&centered_for>=(uint32_t)p->center_ms && s->edge;
    bool enc_ok=!s->encoder_live || s->relative_mm>=s->target_mm;
    if (p->release==T43_DISTANCE && s->encoder_live) enough=s->relative_mm>=s->target_mm && age>=5U;
    if (p->release==T43_JOINT || p->release==T43_ANTICIPATE) {
        enough=age>=(uint32_t)(hold/2) && center_ok && enc_ok &&
               (!s->encoder_live||p->release==T43_JOINT||rate<s->peak_rate*3/4);
        if (!s->encoder_live) enough=(age>=(uint32_t)hold)&&center_ok;
    }
    if (p->state_machine) {
        if (s->phase==T43_EXIT) {
            if (!s->centered || now-s->exit_at>=16U) { release43(s,T43_REACQUIRED); return base; }
            s->flags|=T43_CHANGED|T43_EXIT_BLEND;
            return turn_output43(s,p,sig,reading,base,age,now);
        }
        s->phase=raw==6U?T43_REACQUIRE:T43_ROTATE;
        if (enough && center_ok && (p->release==T43_TIME||enc_ok)) {
            s->phase=T43_EXIT;
            s->exit_at=now;
            s->flags|=T43_REACQUIRED|T43_CHANGED|T43_EXIT_BLEND;
            return turn_output43(s,p,sig,reading,base,age,now);
        }
    } else if (enough) {
        release43(s,0);
        return base;
    }
    int bucket=raw==0U ? T43_LOST : raw==6U ? T43_CENTER :
               reading.kind==SPLIT32 ? T43_SPLIT : opposite ? T43_OPPOSITE : 0;
    if (!(p->mask&T43_ALL) && !(p->mask&bucket)) return base;
    DriveCommand adjusted=turn_output43(s,p,sig,reading,base,age,now);
    if (differs35(base,adjusted)) s->flags|=T43_CHANGED;
    return adjusted;
}

#endif
