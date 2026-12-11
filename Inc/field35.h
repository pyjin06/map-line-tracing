#ifndef FIELD35_H
#define FIELD35_H

#include "field34.h"
#include "steering35.h"
#include "tuning35.h"

typedef struct {
    uint32_t sampled_at, hold_ms, local_ms, brake_ms, assist_ms;
    unsigned previous, seen;
} RunDiag35;

static inline void diag_drive35(RunDiag35 *d, uint32_t now, unsigned action) {
    uint32_t dt=now-d->sampled_at;
    if (d->previous&R35_HOLD) d->hold_ms+=dt;
    if (d->previous&R35_LOCAL) d->local_ms+=dt;
    if (d->previous&R35_BRAKE) d->brake_ms+=dt;
    if (d->previous&R35_ENCODER) d->assist_ms+=dt;
    d->sampled_at=now;
    d->previous=action;
    d->seen|=action;
}

static inline bool hybrid_mode35(Mode33 mode) { return mode==F35_U || mode==F35_U_ENC; }
static inline bool encoder_mode35(Mode33 mode) { return mode==F34_ENC || mode==F35_U_ENC; }

static inline Mode33 next_mode35(Mode33 active) {
    static const Mode33 modes[]={F33_BC300,F34_ABC,F34_AC,F35_U,
#if HYBRID35_ENCODER_MENU
         F35_U_ENC,
#endif
         F34_ENC,F33_ADAPTIVE,F33_BC399};
    for (unsigned i=0; i<sizeof(modes)/sizeof(modes[0]); ++i)
        if (modes[i]==active) return modes[(i+1U)%(sizeof(modes)/sizeof(modes[0]))];
    return modes[0];
}

static inline int race_led35(const Panel33 *p, const RunDiag33 *d, const RunDiag35 *race, const Bench34 *bench,
                            bool calibrated, uint32_t now, Mode33 mode, unsigned finish) {
    if (bench->active || (bench->feedback && now-bench->feedback_at<1750U))
        return panel_led34(p,d,bench,calibrated,now,mode,finish);
    if (p->page==4U) {
        uint32_t t=(now-p->epoch)%5600U;
        if (!d->started) return pulse33(t,2,LED_RED);
        if (t<500U) return LED_WHITE;
        if (t<740U) return 0;
        unsigned slot=(t-740U)/520U;
        static const unsigned flags[]={R35_LOCAL,R35_UPPER,R35_HOLD,R35_ENCODER};
        if (slot<4U) return (t-740U)%520U<280U ? (race->seen&flags[slot]?LED_GREEN:LED_RED) : 0;
        if (t>=3000U && t<3220U) return LED_BLUE;
        if (t>=3400U) {
            unsigned pulses=(race->brake_ms+99U)/100U;
            return pulse33(t-3400U,pulses>6U?6U:pulses,LED_WHITE);
        }
        return 0;
    }
    if (hybrid_mode35(mode) && !p->page) {
        uint32_t t=(now-p->epoch)%4200U;
        if (t<850U) return t<310U || t>=500U ? mode_color33(mode) : 0;
        if (mode==F35_U_ENC && t>=1750U && t<2050U) return calibrated?LED_GREEN:LED_RED;
    }
    return panel_led34(p,d,bench,calibrated,now,mode,finish);
}

#endif
