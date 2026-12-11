#ifndef FIELD34_H
#define FIELD34_H

#include "field33.h"
#include "course34.h"
#include "tuning34.h"

/* 33 holdout used these exact common parameters. Only the policy differs. */
#define FACTOR34(policy_bits) { .high=399, .low=300, .inner=270, .stable_ms=55, .ramp_step=12, \
    .ramp_ms=12, .penalty=25, .hold_ms=50, .middle=0, .edge=-399, .policy=(policy_bits) }
static const Adaptive33 factor_ac34=FACTOR34(HISTORY33);
static const Adaptive33 factor_abc34=FACTOR34(HISTORY33|STABILITY33);

static inline int panel_led34(const Panel33 *panel, const RunDiag33 *diag, const Bench34 *bench,
                             bool calibrated, uint32_t now, Mode33 mode, unsigned finish) {
    if (bench->active) {
        uint32_t t=(now-bench->feedback_at)%3800U;
        if (t<640U) return LED_WHITE;
        if (t<900U || t>=3300U) return 0;
        unsigned i=(t-900U)/600U;
        if ((t-900U)%600U>=350U) return 0;
        return bench->delta[i]>2 ? LED_GREEN : bench->delta[i]<-2 ? LED_RED : LED_YELLOW;
    }
    if (bench->feedback && now-bench->feedback_at<1750U)
        return (now-bench->feedback_at)%500U<340U ? (bench->rejected ? LED_RED : LED_GREEN) : 0;
    if (mode==F34_ENC && panel->page==0) {
        uint32_t t=(now-panel->epoch)%4200U;
        if (t<850U) return t<310U || t>=500U ? LED_BLUE : 0;
        if (t>=1750U && t<2050U) return calibrated ? LED_GREEN : LED_RED;
    }
    return led33(panel,diag,now,mode_color33(mode),finish);
}

#endif
