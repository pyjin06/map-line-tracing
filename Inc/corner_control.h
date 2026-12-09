#ifndef CORNER_CONTROL_H
#define CORNER_CONTROL_H

#include <stdint.h>

#define PWM_MAX 399

/* All four IR inputs must still read black when RaceTimer_Finish is called.
   The real stripe crosses a straight. A wide patch under a turning car can
   produce the same instantaneous reading. Qualify the approach before entry. */
typedef struct {
    uint32_t first_center, last_center, outer_since, black_since;
    uint8_t have_center, on_outer, previous, pending;
} StripeApproach;

static inline int finish_stripe(StripeApproach *a, uint8_t raw, uint32_t now) {
    if (a->have_center && now-a->last_center>45U) a->have_center=0;
    if (raw==15U) {
        if (a->previous!=15U) {
            a->black_since=now;
            a->pending=a->have_center && a->last_center-a->first_center>=70U &&
                       (!a->on_outer || now-a->outer_since<=8U);
            if (!a->pending) a->have_center=0;
        }
        a->previous=raw;
        return a->pending && now-a->black_since>=2U;
    }
    a->pending=0;
    if (raw==6U || raw==4U || raw==2U) {
        a->on_outer=0;
        /* Crossing between the inner sensors is also centre evidence. */
        if (raw==6U || (raw==4U && a->previous==2U) || (raw==2U && a->previous==4U)) {
            if (!a->have_center) a->first_center=now;
            a->have_center=1;
            a->last_center=now;
        }
    } else {
        if (!a->on_outer) a->outer_since=now;
        a->on_outer=1;
        if (now-a->outer_since>=8U) a->have_center=0;
    }
    a->previous=raw;
    return 0;
}

/* Left=-1, right=+1. Times are broad admission windows from the previous
   IR-confirmed landmark. Outer-only always gets maximum differential. */
typedef struct {
    int side;
    uint16_t earliest_ms, latest_ms, assist_ms;
    int inner_pwm, pair_pwm;
    uint8_t bridge_ms;
} PlannedBend;

static const PlannedBend ccw_bends[] = {
    /* side, earliest, latest, assist, inner, pair, bridge */
    {-1,  280, 4000, 1700,   85, -200,  0}, /* bottom perimeter lefts */
    { 1,  950, 6400, 1500, -210, -399, 18}, /* lower inward U */
    {-1,  430, 5000, 1700,   85, -230,  0}, /* lower S exit to right straight */
    { 1, 1050, 7200, 1600, -230, -399, 18}, /* upper inward U beside home */
    {-1,  400, 5200, 1900,  100, -190,  0}  /* top perimeter into home */
};
enum { BEND_COUNT=sizeof(ccw_bends)/sizeof(ccw_bends[0]) };

typedef struct {
    uint32_t anchor_at, match_since;
    unsigned next;
    uint8_t matching, expired;
} CourseGuide;

/* A corner has to be observed to move the plan forward. Split readings,
   missing tape and a centred robot cannot advance it. */
static inline void locate_bend(CourseGuide *g, int firm_side, uint32_t now) {
    if (g->expired || g->next==BEND_COUNT) return;
    const PlannedBend *next=&ccw_bends[g->next];
    uint32_t age=now-g->anchor_at;
    if (age>next->latest_ms) {
        g->expired=1;
    } else if (age<next->earliest_ms || firm_side!=next->side) {
        g->matching=0;
    } else if (!g->matching) {
        g->matching=1;
        g->match_since=now;
    } else if (now-g->match_since>=10U) {
        ++g->next;
        g->anchor_at=now;
        g->matching=0;
    }
}

typedef struct {
    CourseGuide guide;
    uint32_t mask_since, edge_at, directed_at;
    int last_side, edge_side;
    uint8_t previous;
} CornerState;

typedef struct { int side, inner, outer; } WheelCommand;

/* Order of raw bits, left to right: X2 X1 X3 X4. A pair on one side,
   a single extreme and three contiguous sensors have different geometry. */
enum Footprint { GAP, CENTER, INNER, WIDE, PAIR, EDGE, SPLIT };
typedef struct { int8_t side; enum Footprint kind; } Reading;
static const Reading ir[16]={
    { 0,GAP},   { 1,EDGE}, { 1,INNER}, { 1,PAIR},
    {-1,INNER}, {-1,SPLIT},{ 0,CENTER},{ 1,WIDE},
    {-1,EDGE},  { 0,SPLIT},{ 1,SPLIT}, { 1,SPLIT},
    {-1,PAIR},  {-1,SPLIT},{-1,WIDE},  { 0,GAP}
};

static inline WheelCommand corner_command(CornerState *s, uint8_t raw, uint32_t now,
                                          int use_course) {
    Reading r=ir[raw];
    WheelCommand cmd={0,PWM_MAX,PWM_MAX};
    if (raw!=s->previous) {
        s->previous=raw;
        s->mask_since=now;
    }
    uint32_t held=now-s->mask_since;
    int firm=(r.kind==PAIR || r.kind==EDGE);
    const PlannedBend *active=0, *hint=0;
    if (use_course) {
        CourseGuide *g=&s->guide;
        locate_bend(g,firm ? r.side : 0,now);
        uint32_t age=now-g->anchor_at;
        if (!g->expired && g->next && age<=ccw_bends[g->next-1].assist_ms)
            active=&ccw_bends[g->next-1];
        if (active && r.side==active->side) hint=active;
        else if (!g->expired && g->next<BEND_COUNT && age>=ccw_bends[g->next].earliest_ms &&
                 r.side==ccw_bends[g->next].side)
            hint=&ccw_bends[g->next];
    }

    /* In a confirmed tight U, carry yaw briefly through a centre, split or
       gap. Only a real same-side edge refreshes the bridge; opposite clean IR
       cancels it immediately. A short forward arc carries the car out. */
    if (active && active->bridge_ms && s->edge_side==active->side &&
        now-s->edge_at<active->bridge_ms &&
        (r.kind==CENTER || r.kind==SPLIT || r.kind==GAP)) {
        cmd.side=active->side;
        cmd.inner=r.kind==CENTER ? 125 : -210;
        return cmd;
    }
    if (r.kind==CENTER) return cmd;
    if (r.kind==GAP) {
        /* raw=15 here is an unqualified stripe in a corner. */
        if (held<8U && (!s->last_side || now-s->directed_at>65U)) return cmd;
        cmd.side=s->last_side ? s->last_side : 1;
        cmd.inner=-250;
        if (held>=32U) cmd.outer=300;
        return cmd;
    }
    if (r.kind==SPLIT) {
        /* 1011/1101 contain a contiguous pair. For two isolated hits
           prefer recent real steering evidence, then the lit inner sensor. */
        cmd.side=r.side;
        if (raw!=11U && raw!=13U && now-s->directed_at<=45U && s->last_side)
            cmd.side=s->last_side;
        if (cmd.side) cmd.inner=(raw==11U || raw==13U) ? -235 : 65;
        return cmd;
    }

    cmd.side=r.side;
    s->last_side=r.side;
    s->directed_at=now;
    if (s->edge_side!=r.side) s->edge_side=0;
    int returning=s->edge_side==r.side && now-s->edge_at<26U;
    if (r.kind==EDGE) cmd.inner=-PWM_MAX;
    else if (r.kind==PAIR) cmd.inner=hint ? hint->pair_pwm : -320;
    else if (r.kind==WIDE) cmd.inner=100;
    else if (returning) cmd.inner=155;
    /* A predicted bend gets only a short first cue until a real edge
       confirms it. A wrong map position cannot sustain that request. */
    else if (hint && (hint==active || held<20U)) cmd.inner=hint->inner_pwm;
    else cmd.inner=held<16U ? 155 : -150;
    if (firm) {
        s->edge_side=r.side;
        s->edge_at=now;
    }
    return cmd;
}

#endif
