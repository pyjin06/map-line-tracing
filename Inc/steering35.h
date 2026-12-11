#ifndef STEERING35_H
#define STEERING35_H

#include "adaptive33.h"
#include "course34.h"

enum { H35_HOLD=1, H35_LOCAL=2, H35_ENCODER=4 };
enum { R35_HOLD=1, R35_LOCAL=2, R35_BRAKE=4, R35_ENCODER=8, R35_UPPER=16 };

typedef struct {
    Adaptive33 pace;
    int features, confirm_ms, hold_ms, entry_ms, turn_ms, exit_ms, recovery_ms, speed_mm_s, release_mm;
} Hybrid35;

typedef struct {
    UStage stage;
    int8_t side, firm_side, turn_side;
    uint8_t first_firm;
    uint32_t stage_at, firm_at, last_firm, corner_at, turn_at;
    bool corner_seen, edge_seen, turn_trusted;
    uint16_t entries;
    int turn_origin;
} Local35;

static inline bool differs35(DriveCommand a, DriveCommand b) {
    return a.left!=b.left || a.right!=b.right;
}

static inline void observe_local35(Local35 *s, const Hybrid35 *p, const AdaptiveState33 *pace,
                                   Reading32 r, uint8_t raw, uint32_t now) {
    bool firm=r.kind==PAIR32 || r.kind==EDGE32;
    bool clear=r.side && r.kind!=SPLIT32;
    if (firm && r.side!=s->firm_side) {
        s->firm_at=now;
        s->first_firm=raw;
        s->edge_seen=false;
    }
    if (firm) {
        s->last_firm=now;
        s->edge_seen|=r.kind==EDGE32;
    }
    s->firm_side=firm ? (int8_t)r.side : 0;
    uint32_t held=now-s->firm_at;
    if ((firm && held>=4U) || (!raw && pace->guide.last_side) || (clear && pace->score>=8U)) {
        s->corner_seen=true;
        s->corner_at=now;
    }
    if (!(p->features&H35_LOCAL)) return;

    if ((clear && s->side && s->side!=r.side) ||
        (s->stage!=U_NONE && now-s->last_firm>340U && s->stage!=U_EXIT)) {
        s->stage=U_NONE;
        s->side=0;
    }
    if (firm && s->stage==U_NONE && held>=(uint32_t)p->entry_ms &&
        (s->edge_seen || raw!=s->first_firm || pace->score>=7U)) {
        s->stage=U_ENTRY;
        s->stage_at=now;
        s->turn_at=now;
        s->side=(int8_t)r.side;
        ++s->entries;
    }
    if (firm && s->stage!=U_NONE && s->side==r.side &&
        (s->stage==U_REACQUIRE || s->stage==U_EXIT ||
         (s->stage==U_ENTRY && held>=(uint32_t)(p->entry_ms+p->turn_ms)))) {
        s->stage=U_TURN;
    }
    if (raw==6 && (s->stage==U_ENTRY || s->stage==U_TURN)) {
        s->stage=U_REACQUIRE;
        s->stage_at=now;
    }
    if (s->stage==U_REACQUIRE && raw!=6) s->stage=U_TURN;
    if (s->stage==U_REACQUIRE && now-s->stage_at>=(uint32_t)p->exit_ms) {
        s->stage=U_EXIT;
        s->stage_at=now;
    }
    if (s->stage==U_EXIT && now-s->stage_at>=(uint32_t)p->hold_ms/3U) {
        s->stage=U_NONE;
        s->side=0;
    }
}

static inline DriveCommand hybrid35(Local35 *s, AdaptiveState33 *pace, const Hybrid35 *p, uint8_t raw,
                                    uint32_t now, unsigned *action) {
    int cap=adaptive_cap33(pace,&p->pace,raw,now);
    Reading32 r=reading32(raw);
    observe_local35(s,p,pace,r,raw,now);
    bool holds=(p->features&H35_HOLD) && s->corner_seen && now-s->corner_at<(uint32_t)p->hold_ms;
    int low=p->pace.low;
    *action=0;
    if ((holds || s->stage!=U_NONE) && raw==6) *action|=R35_HOLD;
    if (holds && raw==6 && cap>low) {
        *action|=R35_BRAKE;
        cap=low;
        pace->output_cap=low;
        pace->ramp_at=now;
    }
    bool firm=r.kind==PAIR32 || r.kind==EDGE32;
    bool local_limit=s->stage!=U_NONE && (raw==6 || (s->stage==U_TURN && firm));
    if (local_limit && cap>low-24) {
        *action|=R35_LOCAL|R35_BRAKE;
        cap=low-24;
        if (raw==6) {
            pace->output_cap=cap;
            pace->ramp_at=now;
        }
    }
    Tuning32 setting={.strategy=2,.cap=cap,.inner=p->pace.inner,.middle=p->pace.middle,
                      .edge=p->pace.edge,.confirm_ms=p->confirm_ms};
    DriveCommand cmd=steer32(&pace->guide,&pace->history,&setting,raw,now);
    bool active_turn=s->stage==U_ENTRY || s->stage==U_TURN || s->stage==U_REACQUIRE;
    if (active_turn && (r.kind==SPLIT32 || r.kind==LOST32) &&
        now-s->last_firm<=(uint32_t)p->recovery_ms) {
        int inner=p->pace.middle<0 ? p->pace.middle : 0;
        DriveCommand recovery=drive32(s->side,inner,cap<low?cap:low);
        if (differs35(cmd,recovery)) { cmd=recovery; *action|=R35_LOCAL; }
    }
    return cmd;
}

/* The IR path owns all state transitions. Encoder doubt disables this overlay
   immediately and leaves the independently computed IR output available. */
static inline DriveCommand local_encoder35(Local35 *s, const Hybrid35 *p, const Encoder34 *e, bool calibrated,
                                          DriveCommand base, uint8_t raw, uint32_t now, unsigned *action) {
    if (!(p->features&H35_ENCODER) || !calibrated || !trusted34(e) || s->stage==U_NONE) {
        s->turn_trusted=false;
        return base;
    }
    int turn=angle34(e), yaw=yaw34(e);
    if (!s->turn_trusted || s->turn_side!=s->side) {
        s->turn_origin=turn;
        s->turn_side=s->side;
        s->turn_trusted=true;
    }
    Reading32 reading=reading32(raw);
    if (reading.side && reading.side!=s->side && reading.kind!=SPLIT32) return base;
    int speed=velocity34(e), cap=p->pace.high;
    bool turning=s->side*yaw>=70;
    if (turning && speed>p->speed_mm_s && s->stage!=U_EXIT) {
        int reduction=(speed-p->speed_mm_s)/4;
        cap=p->pace.low-(reduction>65?65:reduction);
    }
    bool finishing=s->stage==U_REACQUIRE || s->stage==U_EXIT;
    int turned=s->side*(turn-s->turn_origin);
    if (finishing && raw==6 && turning && turned<p->release_mm && now-s->turn_at<360U && cap>p->pace.low)
        cap=p->pace.low;
    DriveCommand assisted=encoder_trim34(base,cap);
    if (differs35(assisted,base)) *action|=R35_ENCODER|R35_BRAKE;
    return assisted;
}

#endif
