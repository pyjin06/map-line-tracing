#ifndef AI43_FEATURES_H
#define AI43_FEATURES_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum { AI43_FRAMES=32, AI43_FIELDS=29, AI43_LOCAL_FIELDS=25 };
enum { AI43_RAN=1, AI43_LOST=2, AI43_ENCODER=4, AI43_GATE=8, AI43_INVALID=16 };

typedef struct {
    uint32_t tick, changed_at, started_at;
    int32_t previous_counts[4], previous_differential_mm;
    int previous_error;
    unsigned next, raw;
    bool initialized, has_sample, trusted;
    int8_t history[AI43_FRAMES][AI43_FIELDS];
} AI43History;

typedef struct {
    uint32_t tick;
    uint8_t raw, local_stage, course_phase;
    bool course_healthy, enc_trusted;
    int16_t requested[2], applied[2];
    int16_t wheel_mm_s[4];
    int32_t counts[4], travel_mm, differential_mm;
} AI43Inputs;

static inline int ai43_clamp(int value,int lower,int upper) {
    return value<lower ? lower : value>upper ? upper : value;
}

static inline int8_t ai43_scaled(int value,int full) {
    return (int8_t)(ai43_clamp(value,-full,full)*127/full);
}

static inline int ai43_ir_error(unsigned raw) {
    static const int8_t values[]={0,30,10,20,-10,0,0,14,-30,0,0,0,-20,0,-14,0};
    return values[raw&15U];
}

static inline void ai43_reset(AI43History *s) { memset(s,0,sizeof(*s)); }

/* Shared causal preprocessor. It snapshots the current raw IR and the latest
   completed encoder/PWM sample, before any output for the current tick. */
static inline void ai43_observe(AI43History *s,const AI43Inputs *in,bool sample) {
    uint32_t tick=in->tick;
    unsigned raw=in->raw;
    if (!s->initialized) {
        s->initialized=true;
        s->started_at=s->changed_at=tick;
        s->raw=raw;
    }
    if (s->raw!=raw) {
        s->raw=raw;
        s->changed_at=tick;
    }
    if (s->trusted && !in->enc_trusted) {
        for (unsigned i=0;i<AI43_FRAMES;++i) {
            memset(s->history[i]+8,0,12);
            s->history[i][25]=0;
        }
    }
    s->trusted=in->enc_trusted;
    if (!sample) return;
    unsigned dt=s->has_sample ? tick-s->tick : 8U;
    int error=ai43_ir_error(raw);
    int8_t *row=s->history[s->next];
    memset(row,0,AI43_FIELDS);
    for (unsigned i=0;i<4;++i) {
        row[i]=(raw&(8U>>i)) ? 127 : 0;
        if (in->enc_trusted) {
            int32_t delta=s->has_sample ? in->counts[i]-s->previous_counts[i] : 0;
            row[8+i]=ai43_scaled(delta,36);
            row[12+i]=ai43_scaled(in->wheel_mm_s[i],1100);
        }
        s->previous_counts[i]=in->counts[i];
    }
    row[4]=ai43_scaled(error,30);
    if (s->has_sample&&dt>0) row[5]=ai43_scaled((error-s->previous_error)*8/(int)dt,30);
    uint32_t duration=tick-s->changed_at;
    row[6]=ai43_scaled((int)(duration>120U?120U:duration),120);
    row[7]=ai43_scaled((int)(dt>16U?16U:dt)-8,8);
    if (in->enc_trusted) {
        int left=in->wheel_mm_s[0]+in->wheel_mm_s[2],right=in->wheel_mm_s[1]+in->wheel_mm_s[3];
        row[16]=ai43_scaled((left+right)/4,1100);
        row[17]=ai43_scaled((left-right)/2,1250);
        row[18]=s->has_sample ? ai43_scaled(in->differential_mm-s->previous_differential_mm,20) : 0;
        row[19]=127;
        row[25]=ai43_scaled(in->travel_mm,4300);
    }
    for (unsigned i=0;i<2;++i) {
        row[20+i]=ai43_scaled(in->requested[i],399);
        row[22+i]=ai43_scaled(in->applied[i],399);
    }
    row[24]=ai43_scaled(in->local_stage,5);
    uint32_t elapsed=tick-s->started_at;
    row[26]=ai43_scaled((int)(elapsed>14000U?14000U:elapsed),14000);
    row[27]=in->course_healthy ? ai43_scaled(in->course_phase,10) : 0;
    row[28]=in->course_healthy ? 127 : 0;
    if (!s->has_sample) {
        for (unsigned i=0;i<AI43_FRAMES;++i) if (i!=s->next) memcpy(s->history[i],row,AI43_FIELDS);
    }
    s->previous_error=error;
    s->previous_differential_mm=in->differential_mm;
    s->has_sample=true;
    s->tick=tick;
    s->next=(s->next+1U)%AI43_FRAMES;
}

static inline const int8_t *ai43_frame(const AI43History *s,unsigned chronological) {
    return s->history[(s->next+chronological)%AI43_FRAMES];
}

#endif
