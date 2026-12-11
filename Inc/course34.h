#ifndef COURSE34_H
#define COURSE34_H

#include "encoder34.h"
#include "course_control.h"
#include "steering32.h"

enum { E34_BRAKE=1, E34_EXIT=2, E34_RECOVER=4 };
typedef enum { E34_KNOWN, E34_UNCALIBRATED, E34_ENCODER, E34_WINDOW, E34_IR_GAP } Lost34;
typedef struct {
    int base, features, brake_cap, lead_ms, entry_mm, exit_mm, window_percent;
} CourseTuning34;

typedef struct {
    int32_t anchor_mm, anchor_map_mm, anchor_turn, cue_turn, center_mm, prior_straight_mm;
    int32_t recovery_left_mm, position_mm;
    uint32_t cue_at, firm_at, center_at, middle_of_exit_at, last_clean, right_at, uncertainty_at_anchor;
    uint16_t uncertainty_mm, recoveries;
    CoursePhase phase, last_phase;
    UStage stage;
    Lost34 lost;
    int8_t cue;
    bool firm, centered, saw_right, left_for_recovery, exit_ready, center_witness, used_encoder;
} CourseEstimate34;

static inline void course_reset34(CourseEstimate34 *s, uint32_t now) {
    *s=(CourseEstimate34){.last_clean=now,.cue_at=now,.firm_at=now,.center_at=now,.uncertainty_mm=55};
}

static inline void anchor34(CourseEstimate34 *s, CoursePhase phase, int mm, int turn,
                            const CourseTuning34 *p, uint32_t uncertainty) {
    /* Approximate course distances for gating and diagnostics. The alignment
       changes only at observed landmarks. They are not measured distances. */
    static const uint16_t nominal[]={0,505,1120,1450,1620,1810,2060,2380,2870};
    int prediction=s->anchor_map_mm+mm-s->anchor_mm;
    int correction=(nominal[phase]*p->window_percent/100-prediction)/3;
    if (correction>65) correction=65;
    if (correction<-65) correction=-65;
    s->phase=s->last_phase=phase;
    s->stage=course_in_u(phase)?U_TURN:U_NONE;
    s->anchor_mm=mm;
    s->anchor_map_mm=prediction+correction;
    s->anchor_turn=turn;
    s->uncertainty_at_anchor=uncertainty;
    s->position_mm=s->anchor_map_mm;
    s->uncertainty_mm=65;
    s->exit_ready=false;
    s->center_witness=false;
    s->left_for_recovery=false;
    s->saw_right=course_in_u(phase);
    s->lost=E34_KNOWN;
}

static inline void lose34(CourseEstimate34 *s, Lost34 reason) {
    s->left_for_recovery=false;
    s->prior_straight_mm=0;
    s->centered=false;
    s->firm=false;
    s->cue=0;
    s->phase=SENSOR_ONLY;
    s->stage=U_NONE;
    s->lost=reason;
}

static inline void course_read34(CourseEstimate34 *s, const CourseTuning34 *p, const Encoder34 *e,
                                 bool calibrated, uint8_t raw, uint32_t now) {
    if (!calibrated) { lose34(s,E34_UNCALIBRATED); return; }
    if (!trusted34(e)) {
        if (s->used_encoder || e->last_fault) lose34(s,E34_ENCODER);
        return;
    }
    s->used_encoder=true;
    int mm=distance34(e), turn=angle34(e);
    int from_anchor=mm-s->anchor_mm;
    s->position_mm=s->anchor_map_mm+from_anchor;
    unsigned uncertainty=65U+e->uncertain_mm-s->uncertainty_at_anchor+(unsigned)abs34(from_anchor)/6U;
    s->uncertainty_mm=(uint16_t)(uncertainty>65000U ? 65000U : uncertainty);
    Reading32 reading=reading32(raw);
    bool firm=reading.kind==PAIR32 || reading.kind==EDGE32;
    int dir=reading.kind==SPLIT32 ? 0 : reading.side;
    bool center=raw==6U;
    if (center && !s->centered) { s->center_at=now; s->center_mm=mm; }
    if (!center && s->centered) s->prior_straight_mm=mm-s->center_mm;
    s->centered=center;
    if (dir!=s->cue) { s->cue=(int8_t)dir; s->cue_at=s->firm_at=now; s->cue_turn=turn; }
    if (firm && !s->firm) s->firm_at=now;
    s->firm=firm;
    if (center || dir) s->last_clean=now;
    if (firm && dir==1) { s->saw_right=true; s->right_at=now; }
    uint32_t held=now-s->cue_at, centered_for=now-s->center_at;
    bool bend=firm && held>=12U && now-s->firm_at>=6U && dir*(turn-s->cue_turn)>=p->entry_mm &&
              dir*yaw34(e)>=80;
    bool left=bend && dir<0, right=bend && dir>0;
    if (s->phase==SENSOR_ONLY) {
        /* Two fresh, ordered turn witnesses after a central straight. The
           loose distance band rejects the lower U without setting position. */
        int rec_min=1420*p->window_percent/100;
        int rec_max=2520*p->window_percent/100;
        if (s->last_phase<TOP_LEFTS && mm>=rec_min && mm<=rec_max && e->uncertain_mm<480U) {
            if (left && s->prior_straight_mm>=48 && mm<=2170*p->window_percent/100) {
                s->left_for_recovery=true;
                s->recovery_left_mm=mm;
                s->prior_straight_mm=0;
            }
            int between=mm-s->recovery_left_mm;
            if (s->left_for_recovery && between>=95 && between<=590 && right) {
                anchor34(s,UPPER_U,mm,s->cue_turn,p,e->uncertain_mm);
                ++s->recoveries;
            } else if (between>590) s->left_for_recovery=false;
        }
        return;
    }
    if (now-s->last_clean>=155U) { lose34(s,E34_IR_GAP); return; }
    static const uint16_t max_run[]={960,1060,750,680,880,650,720,970,1150};
    if (from_anchor>max_run[s->phase]*p->window_percent/100) { lose34(s,E34_WINDOW); return; }
    switch (s->phase) {
    case DEPART:
        if (left && from_anchor>=245*p->window_percent/100) anchor34(s,BOTTOM_LEFTS,mm,turn,p,e->uncertain_mm);
        break;
    case BOTTOM_LEFTS:
        if (right && from_anchor>=420*p->window_percent/100 && turn-s->anchor_turn<=-170)
            anchor34(s,LOWER_U,mm,s->cue_turn,p,e->uncertain_mm);
        break;
    case LOWER_U:
    case UPPER_U: {
        bool turned=turn-s->anchor_turn>=p->exit_mm && from_anchor>=150*p->window_percent/100;
        if (firm && dir==1) s->stage=U_TURN;
        if (center) {
            s->stage=s->exit_ready?U_EXIT:U_REACQUIRE;
            if (turned && centered_for>=8U) { s->center_witness=true; s->middle_of_exit_at=now; }
            if (turned && centered_for>=19U) { s->exit_ready=true; s->stage=U_EXIT; }
        }
        if (left && turned && s->center_witness && now-s->middle_of_exit_at<=165U)
            anchor34(s,s->phase==LOWER_U?LOWER_EXIT:TOP_LEFTS,mm,turn,p,e->uncertain_mm);
        else if (s->exit_ready && center && centered_for>=65U && mm-s->center_mm>=38)
            anchor34(s,s->phase==LOWER_U?LOWER_EXIT:TOP_LEFTS,mm,turn,p,e->uncertain_mm);
        break;
    }
    case LOWER_EXIT:
        if (center && centered_for>=52U && from_anchor>=64) anchor34(s,MID_STRAIGHT,mm,turn,p,e->uncertain_mm);
        break;
    case MID_STRAIGHT:
        if (left && from_anchor>=95*p->window_percent/100) anchor34(s,UPPER_ENTRY,mm,turn,p,e->uncertain_mm);
        break;
    case UPPER_ENTRY:
        if (right && from_anchor>=72*p->window_percent/100) anchor34(s,UPPER_U,mm,s->cue_turn,p,e->uncertain_mm);
        break;
    case TOP_LEFTS:
        if (center && centered_for>=68U && from_anchor>=120) anchor34(s,HOME_STRAIGHT,mm,turn,p,e->uncertain_mm);
        break;
    default:
        break;
    }
}

static inline DriveCommand encoder_trim34(DriveCommand cmd, int cap) {
    if (cmd.side<0 && cmd.right>cap && cmd.left>cap-12) cmd.left=cap-12;
    if (cmd.side>0 && cmd.left>cap && cmd.right>cap-12) cmd.right=cap-12;
    return cap32(cmd,cap);
}

static inline DriveCommand course_drive34(const CourseEstimate34 *s, const Encoder34 *e,
                                         const CourseTuning34 *p, DriveCommand cmd, uint8_t raw,
                                         uint32_t now, unsigned *action) {
    *action=0;
    if (!trusted34(e) || s->phase==SENSOR_ONLY || s->uncertainty_mm>280U) return cmd;
    int local=distance34(e)-s->anchor_mm;
    bool entering=s->phase==BOTTOM_LEFTS || s->phase==UPPER_ENTRY;
    if ((p->features&E34_BRAKE) && entering && raw!=0 && raw!=15 && cmd.side>=0 && velocity34(e)>60) {
        int expected=(s->phase==UPPER_ENTRY ? 228 : 590)*p->window_percent/100;
        int lead=velocity34(e)*p->lead_ms/1000;
        if (local>=expected/3 && local+lead>=expected && local<expected+170 &&
            (cmd.left>p->brake_cap || cmd.right>p->brake_cap)) {
            cmd=encoder_trim34(cmd,p->brake_cap);
            *action|=E34_BRAKE;
        }
    }
    if (!course_in_u(s->phase)) return cmd;
    if ((p->features&E34_EXIT) && raw==6 && s->saw_right && !s->exit_ready &&
        (cmd.left>p->brake_cap || cmd.right>p->brake_cap)) {
        cmd=encoder_trim34(cmd,p->brake_cap);
        *action|=E34_EXIT;
    }
    if ((p->features&E34_RECOVER) && !s->exit_ready && s->saw_right && now-s->right_at<=26U &&
        yaw34(e)>105 && local<360 && (raw==0 || reading32(raw).kind==SPLIT32) && cmd.side!=1) {
        cmd=(DriveCommand){p->brake_cap,-180,1};
        *action|=E34_RECOVER;
    }
    return cmd;
}

#endif
