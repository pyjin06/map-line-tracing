#ifndef ENCODER_PACE_H
#define ENCODER_PACE_H

/* Two straights with identifiable ends: start stripe to first left bend,
   then the last left bend to the finish stripe. State lives in RAM. */
#define PACE_WHEELS 4
#define PACE_BEND_SAMPLES 8U
#define PACE_MIN_SPAN_SAMPLES 100U
#define PACE_STALL_SAMPLES 60U

typedef struct {
    int32_t net;
    uint32_t travel;
    unsigned still;
    uint8_t bad;
} PaceWheel;

typedef struct {
    PaceWheel wheel[PACE_WHEELS];
    unsigned samples;
} PaceSpan;

static TIM_HandleTypeDef *const pace_timer[PACE_WHEELS]={&htim2,&htim3,&htim4,&htim5};
static uint16_t pace_previous[PACE_WHEELS];
static uint8_t pace_trained_mask;
static int32_t pace_reference[2][PACE_WHEELS];
static PaceSpan pace_trial[2];
static unsigned pace_bends, pace_votes;
static int pace_vote_side;
static uint32_t pace_last_bend, pace_last_line, pace_last_sample;
static uint8_t pace_invalid, pace_previous_forward;

static void encoder_pace_start(uint32_t now) {
    memset(pace_trial,0,sizeof pace_trial);
    pace_bends=pace_votes=0U;
    pace_vote_side=0;
    pace_previous_forward=0U;
    pace_invalid=requested_x!=0;
    pace_last_sample=pace_last_line=pace_last_bend=now;
    for (int i=0; i<PACE_WHEELS; ++i)
        pace_previous[i]=(uint16_t)__HAL_TIM_GET_COUNTER(pace_timer[i]);
}

static int pace_observed_side(uint8_t mask) {
    if (mask==8U || mask==12U || mask==14U) return -1;
    if (mask==1U || mask==3U || mask==7U) return 1;
    return 0;
}

/* Collapse successive same-direction bends. Two right-hand pockets,
   separated by a left, locate the final top section of the CCW lap. */
static void pace_observe_bend(int side, uint32_t now) {
    if (!side) {
        if (pace_votes) --pace_votes;
        return;
    }
    if (side!=pace_vote_side) pace_votes=0U;
    pace_vote_side=side;
    if (pace_votes<PACE_BEND_SAMPLES) ++pace_votes;
    if (pace_votes<PACE_BEND_SAMPLES) return;

    if (pace_bends==5U) {
        if (side>0) pace_invalid=1U;
        if (pace_trial[1].samples) memset(&pace_trial[1],0,sizeof pace_trial[1]);
        return;
    }
    int expected=pace_bends%2U ? 1 : -1;
    if (!pace_bends && side!=expected) pace_invalid=1U;
    if (side==expected && now-pace_last_bend>=200U) {
        ++pace_bends;
        pace_last_bend=now;
        pace_previous_forward=0U;
    }
}

static void encoder_pace_sample(uint8_t raw, uint8_t filtered, uint32_t now) {
    if (pace_invalid) return;
    if (finish_armed && now-pace_last_sample>30U) pace_invalid=1U;
    pace_last_sample=now;
    if (raw && filtered) pace_last_line=now;
    if (finish_armed && now-pace_last_line>=80U) pace_invalid=1U;
    if (pace_invalid) return;

    int side=pace_observed_side(raw);
    if (finish_armed) pace_observe_bend(side==pace_observed_side(filtered) ? side : 0,now);
    int segment=pace_bends==0U ? 0 : pace_bends==5U ? 1 : -1;
    int forward=finish_armed && segment>=0 && !turn_side &&
                applied_left>0 && applied_right>0 &&
                raw && filtered && !((raw|filtered)&9U);
    int count=forward && pace_previous_forward;
    pace_previous_forward=forward;
    if (count) ++pace_trial[segment].samples;
    for (int i=0; i<PACE_WHEELS; ++i) {
        uint16_t current=(uint16_t)__HAL_TIM_GET_COUNTER(pace_timer[i]);
        uint16_t wrapped=(uint16_t)(current-pace_previous[i]);
        pace_previous[i]=current; /* advance even through a pivot */
        if (!count) continue;

        PaceWheel *w=&pace_trial[segment].wheel[i];
        if (w->bad) continue;
        int32_t delta=wrapped<=32767U ? (int32_t)wrapped : (int32_t)wrapped-65536;
        int32_t magnitude=delta<0 ? -delta : delta;
        w->net+=delta;
        w->travel+=(uint32_t)magnitude;
        w->still=delta ? 0U : w->still+1U;
        /* Reject ambiguous wrap, a stalled signal or an implausible
           accumulator before computing percentages in 32-bit arithmetic. */
        if (wrapped==32768U || w->still>=PACE_STALL_SAMPLES || w->travel>10000000U)
            w->bad=1U;
    }
}

static int pace_direction_clean(const PaceWheel *w) {
    uint32_t distance=(uint32_t)abs((int)w->net);
    return !w->bad && distance>=w->travel-w->travel/10U;
}

static void encoder_pace_finish(void) {
    if (pace_trained_mask || pace_invalid || pace_bends!=5U) return;
    if (pace_trial[0].samples<PACE_MIN_SPAN_SAMPLES ||
        pace_trial[1].samples<PACE_MIN_SPAN_SAMPLES) return;
    uint8_t usable=0U;
    unsigned channels=0U;
    for (int i=0; i<PACE_WHEELS; ++i) {
        const PaceWheel *a=&pace_trial[0].wheel[i], *b=&pace_trial[1].wheel[i];
        if (a->travel<32U || b->travel<32U || !pace_direction_clean(a) ||
            !pace_direction_clean(b) || (a->net<0)!=(b->net<0)) continue;
        pace_reference[0][i]=a->net;
        pace_reference[1][i]=b->net;
        usable |= 1U<<i;
        ++channels;
    }
    if (channels>=2U) pace_trained_mask=usable;
}

/* Each qualified channel uses its own sign and distance. Only a
   corroborated estimate can replace GTY's target. Use the furthest wheel
   for braking, and wait for the slowest wheel before accelerating. */
static int encoder_pace_target(uint32_t stable, int gty_target) {
    if (!pace_trained_mask || pace_invalid || !finish_armed) return gty_target;
    int segment=pace_bends==0U ? 0 : pace_bends==5U ? 1 : -1;
    if (segment<0) return gty_target;
    int leading=0, trailing=100;
    const PaceSpan *span=&pace_trial[segment];
    for (int i=0; i<PACE_WHEELS; ++i) {
        if (!(pace_trained_mask & (1U<<i))) continue;
        const PaceWheel *w=&span->wheel[i];
        int32_t ref=pace_reference[segment][i];
        if (w->bad || (w->travel>=32U && !pace_direction_clean(w))) {
            pace_invalid=1U;
            return gty_target;
        }
        int progress=(int)(100*w->net/ref);
        if (progress < -3 || progress>120) {
            pace_invalid=1U;
            return gty_target;
        }
        if (progress>leading) leading=progress;
        if (progress<trailing) trailing=progress;
    }
    if (leading-trailing>18) {
        pace_invalid=1U;
        return gty_target;
    }
    /* Ease into the first corner. The finish stripe ends a straight,
       so keep its centered speed through the timing line. */
    if (segment==0 && leading>=83) return STRAIGHT_PWM;
    if (segment==0 && leading>=70) return FAST_PWM;
    if (trailing>=(segment ? 40 : 5) && stable>=(segment ? 140U : 50U))
        return 365;
    return gty_target;
}

#endif
