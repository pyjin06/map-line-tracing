#include "preview_odometer.h"
#include "stm32f1xx_hal.h"

extern TIM_HandleTypeDef htim2, htim3, htim4, htim5;
static TIM_HandleTypeDef *const encoder[]={&htim2,&htim3,&htim4,&htim5};

enum { WHEELS=4, UNITY=256, CAL_TICKS=48, POSITION_LIMIT=500000 };
typedef struct {
    uint16_t last;
    int32_t total, forward_net;
    uint32_t forward_travel;
} Wheel;

static Wheel wheel[WHEELS];
/* Keep a single scale and polarity for both the teaching and racing laps.
   Positive raw counts can mean either physical direction on each motor. */
static int signed_gain[WHEELS];
static int state;
static uint8_t first_sample;
static uint32_t start_tick, previous_tick, last_motion, forward_ms, window_ms, progress;

void preview_odo_start(void) {
    progress=forward_ms=window_ms=0U;
    first_sample=1U;
    state=0;
    for (int i=0; i<WHEELS; ++i)
        wheel[i]=(Wheel){.last=(uint16_t)__HAL_TIM_GET_COUNTER(encoder[i])};
}

static uint32_t magnitude(int32_t value) {
    return (uint32_t)(value<0 ? -value : value);
}

/* Use known forward motion to calibrate or check every channel. Masking a
   missing wheel would give one side extra weight during a pivot. */
static int qualify_forward(void) {
    uint32_t least=UINT32_MAX, most=0U, sum=0U;
    for (int i=0; i<WHEELS; ++i) {
        uint32_t ticks=magnitude(wheel[i].forward_net);
        if (state==0 && ticks<CAL_TICKS) return 0;
        if (!ticks || ticks*10U<wheel[i].forward_travel*8U) return -1;
        if (signed_gain[i] && ((wheel[i].forward_net<0)!=(signed_gain[i]<0))) return -1;
        /* After calibration compare the four channels in the same units. */
        uint32_t corrected=signed_gain[i] ? ticks*magnitude(signed_gain[i])/UNITY : ticks;
        if (corrected<least) least=corrected;
        if (corrected>most) most=corrected;
        sum+=ticks;
    }
    if (most>2U*least+4U) return -1;
    for (int i=0; i<WHEELS; ++i) {
        if (!signed_gain[i]) {
            int gain=(int)(sum*UNITY/(WHEELS*magnitude(wheel[i].forward_net)));
            signed_gain[i]=wheel[i].forward_net<0 ? -gain : gain;
        }
        wheel[i].forward_net=0;
        wheel[i].forward_travel=0U;
    }
    window_ms=0U;
    return 1;
}

int preview_odo_sample(uint32_t now, int straight_forward, uint32_t *distance) {
    *distance=progress;
    if (state<0) return -1;
    if (first_sample) {
        start_tick=previous_tick=last_motion=now;
        first_sample=0U;
    }
    uint32_t dt=now-previous_tick;
    previous_tick=now;
    if (dt>40U || (!state && now-start_tick>1500U)) return state=-1;
    forward_ms=straight_forward ? forward_ms+dt : 0U;
    /* Omit the first 20 ms after a turn so a coasting or reversing inner
       wheel is not mistaken for a forward-polarity observation. */
    int measure=forward_ms>=20U;
    if (measure) window_ms+=dt;
    for (int i=0; i<WHEELS; ++i) {
        Wheel *w=&wheel[i];
        uint16_t sample=(uint16_t)__HAL_TIM_GET_COUNTER(encoder[i]);
        uint16_t wrapped=(uint16_t)(sample-w->last);
        int32_t delta=wrapped<32768U ? (int32_t)wrapped : (int32_t)wrapped-65536;
        w->last=sample;
        /* With the configured 16-bit ARR, wrap is routine. An implausible
           step instead indicates a reset, jump or sampling gap. */
        if (magnitude(delta)>64U*(dt+1U)) return state=-1;
        if (delta) last_motion=now;
        w->total+=delta;
        if (magnitude(w->total)>POSITION_LIMIT) return state=-1;
        if (measure) {
            w->forward_net+=delta;
            w->forward_travel+=magnitude(delta);
        }
    }
    if (state && now-last_motion>250U) return state=-1;
    if (window_ms>=(state ? 120U : 48U))
        state=qualify_forward();
    if (state!=1) return state;

    /* Mean signed travel across both sides approximates chassis progress:
       in-place turns cancel. Take the high-water mark only AFTER summing
       total signed travel, so small reversals do not inflate distance. */
    int32_t weighted=0;
    for (int i=0; i<WHEELS; ++i)
        weighted+=wheel[i].total*signed_gain[i];
    int32_t ticks=weighted/(WHEELS*UNITY);
    if (ticks>0 && (uint32_t)ticks>progress) progress=(uint32_t)ticks;
    *distance=progress;
    return 1;
}
