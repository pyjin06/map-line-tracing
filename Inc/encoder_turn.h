#ifndef ENCODER_TURN_H
#define ENCODER_TURN_H

#include <stdint.h>

enum {
    TURN_SAMPLE_MS=4, TURN_ENTRY_MS=14, TURN_CENTER_MS=7, TURN_EXIT_MAX_MS=20,
    TURN_EXIT_COUNTS=30, TURN_PWM=399,
    TURN_STRAIGHT=0, TURN_ENTRY, TURN_ARC, TURN_EXIT, TURN_SEARCH
};

typedef struct {
    uint16_t previous[4];
    uint32_t sampled_at, entered_at, centered_at;
    int rate[2];
    int turned;
    int8_t corner_side, last_side;
    uint8_t rate_valid, center_seen, phase, feedback;
} EncoderTurn;

typedef struct { int side, inner, outer; } EncoderTurnCommand;

static inline int turn_abs(int n) { return n<0 ? -n : n; }

static inline int turn_clamp(int n, int min, int max) {
    return n<min ? min : n>max ? max : n;
}

static inline int encoder_delta(uint16_t current, uint16_t previous) {
    unsigned wrapped=(uint16_t)(current-previous);
    return wrapped<32768U ? (int)wrapped : (int)wrapped-65536;
}

static inline void encoder_turn_reset(EncoderTurn *s, const uint16_t wheel[4], uint32_t now) {
    *s=(EncoderTurn){0};
    for (unsigned i=0;i<4;++i) s->previous[i]=wheel[i];
    s->sampled_at=now;
}

static inline int encoder_pair_agrees(int a, int b) {
    int magnitude=turn_abs(a)+turn_abs(b);
    return magnitude<=180 && turn_abs(a-b)<=3+magnitude/3;
}

static inline void encoder_turn_sample(EncoderTurn *s, const uint16_t wheel[4], uint32_t now) {
    uint32_t elapsed=now-s->sampled_at;
    if (elapsed<TURN_SAMPLE_MS) return;
    int delta[4];
    for (unsigned i=0;i<4;++i) {
        delta[i]=encoder_delta(wheel[i],s->previous[i]);
        s->previous[i]=wheel[i];
    }
    s->sampled_at=now;
    /* The class board maps left rear/front to TIM2/4 and right to TIM3/5.
       The recorded forward run increments the left timers and decrements right. */
    uint8_t valid=elapsed<=20U && encoder_pair_agrees(delta[0],delta[2]) &&
                                      encoder_pair_agrees(delta[1],delta[3]);
    if (valid) {
        int left=(delta[0]+delta[2])/2;
        int right=-(delta[1]+delta[3])/2;
        s->turned=turn_clamp(s->turned+s->corner_side*(left-right),-4096,4096);
        left=left*TURN_SAMPLE_MS/(int)elapsed;
        right=right*TURN_SAMPLE_MS/(int)elapsed;
        s->rate[0]=s->rate_valid ? (s->rate[0]+left)/2 : left;
        s->rate[1]=s->rate_valid ? (s->rate[1]+right)/2 : right;
    }
    s->rate_valid=valid;
}

/* Use the measured forward speed of the outer side to form a target inner
   speed. Keep the trim within the requested polarity to avoid rearming the
   H-bridge delay because of a noisy encoder sample. */
static inline EncoderTurnCommand encoder_arc(EncoderTurn *s, int side, int inner,
                                             int outer, int ratio) {
    unsigned in=side<0 ? 0U : 1U;
    int outer_rate=s->rate[1U-in];
    if (s->rate_valid && outer_rate>=5) {
        int error=outer_rate*ratio/100-s->rate[in];
        int trim=turn_clamp(4*error,-100,100);
        inner=inner<0 ? turn_clamp(inner+trim,-TURN_PWM,-65)
                      : turn_clamp(inner+trim,65,360);
        s->feedback=1;
    }
    return (EncoderTurnCommand){side,inner,outer};
}

static inline EncoderTurnCommand encoder_turn_command(EncoderTurn *s, uint8_t raw, uint32_t now) {
    /* X2 X1 X3 X4. Only a contiguous outer pair or isolated outer
       sensor starts an aggressive turn. Maintain the side on ambiguous hits. */
    static const int8_t direction[16]={0,1,1,1,-1,-1,0,1,-1,0,1,1,-1,-1,-1,0};
    s->feedback=0;
    if (raw==6U || raw==15U) {
        if (!s->center_seen) {
            s->center_seen=1;
            s->centered_at=now;
        }
        uint32_t centered_for=now-s->centered_at;
        /* Allow a short forward exit arc if the centre is hit before the
           encoders show any appreciable turn. IR wins after a bounded delay. */
        int early=s->rate_valid && s->turned<TURN_EXIT_COUNTS && centered_for<TURN_EXIT_MAX_MS;
        if (s->corner_side && (centered_for<TURN_CENTER_MS || early)) {
            s->phase=TURN_EXIT;
            return (EncoderTurnCommand){s->corner_side,270,TURN_PWM};
        }
        s->corner_side=0;
        s->phase=TURN_STRAIGHT;
        return (EncoderTurnCommand){0,TURN_PWM,TURN_PWM};
    }
    s->center_seen=0;

    if (!raw || raw==9U) {
        s->phase=TURN_SEARCH;
        int side=s->corner_side ? s->corner_side : s->last_side;
        if (!side) return (EncoderTurnCommand){0,270,270};
        return encoder_arc(s,side,-210,340,-50);
    }

    int side=direction[raw];
    if (raw==5U || raw==10U) {
        if (s->corner_side) side=s->corner_side;
        s->phase=TURN_ARC;
        return encoder_arc(s,side,175,TURN_PWM,45);
    }
    s->last_side=side;
    if (raw==2U || raw==4U) {
        s->phase=s->corner_side==side ? TURN_EXIT : TURN_ARC;
        return encoder_arc(s,side,s->corner_side==side ? 215 : 270,TURN_PWM,65);
    }
    if (raw==7U || raw==14U) {
        s->phase=TURN_ARC;
        return encoder_arc(s,side,145,TURN_PWM,38);
    }

    if (s->corner_side!=side) {
        s->corner_side=side;
        s->entered_at=now;
        s->turned=0;
    }
    int extreme=raw==1U || raw==8U;
    if (now-s->entered_at<TURN_ENTRY_MS) {
        s->phase=TURN_ENTRY;
        return (EncoderTurnCommand){side,extreme ? -TURN_PWM : -320,TURN_PWM};
    }
    s->phase=TURN_ARC;
    return encoder_arc(s,side,extreme ? -250 : -135,TURN_PWM,extreme ? -62 : -35);
}

#endif
