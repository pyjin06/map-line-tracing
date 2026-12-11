#ifndef ENCODER34_H
#define ENCODER34_H

#include <stdbool.h>
#include <stdint.h>

enum { ENC34_SAMPLE_MS=8, ENC34_MAX_GAP_MS=24, ENC34_STILL_MS=112, ENC34_GOOD_SAMPLES=5 };
typedef enum { ENC34_OK, ENC34_WARMUP, ENC34_GAP, ENC34_JUMP, ENC34_PAIR, ENC34_STILL, ENC34_POLARITY } EncoderFault34;
typedef struct { uint32_t um_per_count[4]; } Calibration34;

typedef struct {
    uint16_t previous[4];
    uint32_t sampled_at, moved_at[4], drive_since[2];
    int32_t total[4];
    int64_t left_um, right_um;
    int16_t speed[4];
    int8_t drive_sign[2];
    uint8_t good;
    EncoderFault34 reason, last_fault;
    uint32_t faults, uncertain_mm;
} Encoder34;

static inline int abs34(int x) { return x<0 ? -x : x; }
static inline int sign34(int x) { return (x>0)-(x<0); }

/* Distances between two samples must be strictly shorter than half a cycle. */
static inline int delta34(uint16_t next, uint16_t previous) {
    unsigned delta=(uint16_t)(next-previous);
    return delta<32768U ? (int)delta : (int)delta-65536;
}

static inline int forward34(unsigned i, int delta) { return (i&1U) ? -delta : delta; }

/* Four normalized totals from a measured one metre, one baseline per wheel. */
static inline bool calibrate34(Calibration34 *cal, const int32_t count[4]) {
    int total=0;
    for (unsigned i=0; i<4; ++i) {
        if (count[i]<120 || count[i]>60000) return false;
        total+=count[i];
    }
    for (unsigned i=0; i<4; ++i) {
        if (abs34(count[i]*4-total)>total/4) return false;
    }
    for (unsigned i=0; i<4; ++i) cal->um_per_count[i]=1000000U/(uint32_t)count[i];
    return true;
}

static inline bool calibrated34(const Calibration34 *cal) { return cal->um_per_count[0]!=0U; }
static inline bool trusted34(const Encoder34 *s) { return s->reason==ENC34_OK; }
static inline int32_t distance34(const Encoder34 *s) { return (int32_t)((s->left_um+s->right_um)/2000); }
static inline int32_t angle34(const Encoder34 *s) { return (int32_t)((s->left_um-s->right_um)/1000); }
static inline int velocity34(const Encoder34 *s) {
    return (s->speed[0]+s->speed[1]+s->speed[2]+s->speed[3])/4;
}
static inline int yaw34(const Encoder34 *s) {
    return (s->speed[0]+s->speed[2]-s->speed[1]-s->speed[3])/2;
}

static inline void encoder_reset34(Encoder34 *s, const uint16_t counts[4], uint32_t now) {
    *s=(Encoder34){.sampled_at=now,.reason=ENC34_WARMUP};
    for (unsigned i=0; i<4; ++i) {
        s->previous[i]=counts[i];
        s->moved_at[i]=now;
    }
}

static inline void encoder_fault34(Encoder34 *s, EncoderFault34 reason, uint32_t gap) {
    if (s->reason!=reason) ++s->faults;
    s->reason=s->last_fault=reason;
    s->good=0;
    if (s->uncertain_mm<4000U) s->uncertain_mm+=gap>80U ? 160U : gap*2U;
    for (unsigned i=0; i<4; ++i) s->speed[i]=0;
}

/* The two drive inputs are applied PWM, held for this sampling window. */
static inline void encoder_read34(Encoder34 *s, const Calibration34 *cal, const uint16_t counts[4],
                                  uint32_t now, int left_pwm, int right_pwm) {
    int pwm[2]={left_pwm,right_pwm};
    for (unsigned side=0; side<2; ++side) {
        int8_t sign=abs34(pwm[side])>=155 ? (int8_t)sign34(pwm[side]) : 0;
        if (sign!=s->drive_sign[side]) {
            s->drive_sign[side]=sign;
            s->drive_since[side]=now;
        }
    }
    uint32_t dt=now-s->sampled_at;
    if (dt<ENC34_SAMPLE_MS) return;
    s->sampled_at=now;
    int delta[4], distance[4];
    EncoderFault34 fault=dt>ENC34_MAX_GAP_MS ? ENC34_GAP : ENC34_OK;
    bool metric=calibrated34(cal), moving=false;
    for (unsigned i=0; i<4; ++i) {
        delta[i]=forward34(i,delta34(counts[i],s->previous[i]));
        s->previous[i]=counts[i];
        uint32_t scale=metric ? cal->um_per_count[i] : 1000U;
        distance[i]=delta[i]*(int)scale;
        uint32_t bound=metric ? dt*3000U+4U*scale : 1200000U;
        if (fault==ENC34_OK && (abs34(delta[i])==32768 || (uint32_t)abs34(distance[i])>bound)) fault=ENC34_JUMP;
        if (delta[i]) s->moved_at[i]=now;
        moving|=delta[i]!=0;
    }
    if (fault!=ENC34_OK) {
        encoder_fault34(s,fault,dt);
        return;
    }
    for (unsigned i=0; i<4; ++i) s->total[i]+=delta[i];
    for (unsigned i=0; i<4; ++i) {
        unsigned side=i&1U;
        uint32_t held=now-s->drive_since[side];
        if (s->drive_sign[side] && held>=ENC34_STILL_MS && now-s->moved_at[i]>=ENC34_STILL_MS)
            fault=ENC34_STILL;
        else if (s->drive_sign[side] && held>=64U && s->drive_sign[side]*distance[i]<-1800 && fault==ENC34_OK)
            fault=ENC34_POLARITY;
    }
    for (unsigned side=0; side<2; ++side) {
        int a=distance[side], b=distance[side+2];
        int tolerance=2200+(abs34(a)+abs34(b))/4;
        if (abs34(a-b)>tolerance && fault==ENC34_OK) fault=ENC34_PAIR;
    }
    if (fault!=ENC34_OK) {
        encoder_fault34(s,fault,dt);
        return;
    }
    if (metric) {
        s->left_um+=(distance[0]+distance[2])/2;
        s->right_um+=(distance[1]+distance[3])/2;
    }
    for (unsigned i=0; i<4; ++i) {
        int instant=metric ? distance[i]/(int)dt : 0;
        s->speed[i]=(int16_t)((2*s->speed[i]+instant)/3);
    }
    if (moving && s->good<ENC34_GOOD_SAMPLES) ++s->good;
    s->reason=s->good>=ENC34_GOOD_SAMPLES ? ENC34_OK : ENC34_WARMUP;
}

/* Idle-only inspection. Read by the debugger without writing TIM CNT. */
typedef struct {
    uint16_t raw[4];
    int32_t delta[4];
    uint32_t sampled_at, feedback_at;
    bool active, rejected, feedback;
} Bench34;

static inline void bench_reset34(volatile Bench34 *b, const uint16_t raw[4], uint32_t now) {
    *b=(Bench34){.active=true,.sampled_at=now,.feedback_at=now};
    for (unsigned i=0; i<4; ++i) b->raw[i]=raw[i];
}

static inline void bench_read34(volatile Bench34 *b, const uint16_t raw[4], uint32_t now) {
    if (now-b->sampled_at<ENC34_SAMPLE_MS) return;
    b->sampled_at=now;
    for (unsigned i=0; i<4; ++i) {
        int delta=forward34(i,delta34(raw[i],b->raw[i]));
        if (abs34(delta)>3000) b->rejected=true;
        else b->delta[i]+=delta;
        b->raw[i]=raw[i];
    }
}

static inline void bench_finish34(volatile Bench34 *b, Calibration34 *cal, uint32_t now) {
    int32_t count[4];
    for (unsigned i=0; i<4; ++i) count[i]=b->delta[i];
    b->rejected=b->rejected || !calibrate34(cal,count);
    b->active=false;
    b->feedback=true;
    b->feedback_at=now;
}

#endif
