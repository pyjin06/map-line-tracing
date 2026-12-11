#ifndef DIAG33_H
#define DIAG33_H

#include <stdbool.h>
#include <stdint.h>

enum { D33_R=4, D33_G=8, D33_B=16, D33_W=28 };
enum { D33_NEXT_MODE=1, D33_NEXT_PAGE, D33_NEXT_FINISH, D34_CALIBRATE };

typedef struct {
    uint32_t changed, pressed, epoch;
    uint8_t raw, stable, gesture, page;
    bool locked;
} Panel33;

static inline void lock33(Panel33 *p, uint32_t now) {
    *p = (Panel33){.raw=UINT8_MAX,.locked=true,.epoch=now};
}

static inline unsigned keys_pages33(Panel33 *p, unsigned raw, uint32_t now, unsigned pages) {
    if (raw != p->raw) {
        p->raw=(uint8_t)raw;
        p->changed=now;
    }
    if (raw==3 || (p->gesture && raw && raw!=p->gesture)) {
        p->locked=true;
        p->gesture=0;
    }
    if (now-p->changed<40U) return 0;
    if (p->locked) {
        if (!raw) { p->locked=false; p->stable=0; }
        return 0;
    }
    if (p->stable==raw) return 0;
    p->stable=(uint8_t)raw;
    if (raw) {
        p->gesture=(uint8_t)raw;
        p->pressed=p->changed;
        return 0;
    }
    bool held=p->changed-p->pressed>=800U;
    unsigned action=p->gesture==2 ? (held ? D33_NEXT_FINISH : D33_NEXT_PAGE) :
                    p->gesture==1 ? (held ? D34_CALIBRATE : D33_NEXT_MODE) : 0U;
    p->gesture=0;
    if (action && action!=D34_CALIBRATE) {
        if (action==D33_NEXT_PAGE) p->page=(p->page+1U)%pages;
        else p->page=0;
        p->epoch=now;
    }
    return action;
}

static inline unsigned keys33(Panel33 *p, unsigned raw, uint32_t now) {
    return keys_pages33(p,raw,now,4U);
}

typedef struct {
    uint32_t measured_ms, max_ms, sampled_at, lost_at;
    uint8_t last_phase, fault;
    bool max_active, upper_seen, upper_used, losing, prolonged_loss, finish_called, started;
} RunDiag33;

static inline void diag_start33(RunDiag33 *d, uint32_t now) {
    *d=(RunDiag33){.sampled_at=now,.started=true};
}

static inline void diag_pwm33(RunDiag33 *d, uint32_t now, int l, int r, int maximum) {
    uint32_t span=now-d->sampled_at;
    d->measured_ms+=span;
    if (d->max_active) d->max_ms+=span;
    d->sampled_at=now;
    d->max_active=l>=maximum && r>=maximum;
}

static inline void diag_sensor33(RunDiag33 *d, uint32_t now, uint8_t raw,
                                unsigned phase, unsigned fault, unsigned action) {
    if (phase<9U) d->last_phase=(uint8_t)phase;
    if (phase==6U) {
        d->upper_seen=true;
        if (action) d->upper_used=true;
    }
    if (fault) d->fault=(uint8_t)fault;
    if (raw) d->losing=false;
    else if (!d->losing) {
        d->losing=true;
        d->lost_at=now;
    } else if (now-d->lost_at>=250U) d->prolonged_loss=true;
}

static inline unsigned diag_ratio33(const RunDiag33 *d) {
    return d->measured_ms ? (unsigned)(((uint64_t)d->max_ms*100U)/d->measured_ms) : 0;
}

static inline int pulse33(uint32_t t, unsigned count, int color) {
    return t/260U<count && t%260U<130U ? color : 0;
}

static inline int led33(const Panel33 *p, const RunDiag33 *d, uint32_t now, int mode_color, unsigned finish) {
    uint32_t t=(now-p->epoch)%4200U;
    if (p->page==0) {
        if (t<850U) return mode_color;
        if (t>=1100U && t<1410U) return finish==0 ? D33_R : finish==1 ? D33_G : D33_R|D33_B;
        return 0;
    }
    if (!d->started) return pulse33(t, 2, D33_R);
    if (p->page==1) {
        if (t<680U) return D33_B;
        return t>=900U ? pulse33(t-900U,d->last_phase+1U,D33_W) : 0;
    }
    if (p->page==2) {
        if (t<660U) return D33_G|D33_B;
        if (t<900U) return 0;
        unsigned slot=(t-900U)/600U;
        bool flags[]={d->upper_seen,d->upper_used,d->fault!=0,d->prolonged_loss,d->finish_called};
        return slot<5U && (t-900U)%600U<310U ? (flags[slot] ? D33_G : D33_R) : 0;
    }
    if (t<660U) return D33_R|D33_G;
    if (t>=900U && t<2450U)
        return pulse33(t-900U,(diag_ratio33(d)+19U)/20U,D33_W);
    if (t>=2630U && t<2860U) return D33_R;
    return t>=2900U ? pulse33(t-2900U,d->fault,D33_R) : 0;
}

#endif
