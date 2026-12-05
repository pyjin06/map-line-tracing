#include "exit_feedback.h"
#include "stm32f1xx_hal.h"
#include <stdlib.h>
#include <string.h>

extern TIM_HandleTypeDef htim2, htim3, htim4, htim5;
static TIM_HandleTypeDef *const encoder[]={&htim2,&htim3,&htim4,&htim5};
enum { WHEELS=4, WINDOW_MS=16, POLARITY_TICKS=40, GAIN_ONE=256 };
typedef struct {
    uint16_t last;
    int net, travel, reference, reference_travel, gain;
    uint32_t moved_at;
} Wheel;
static Wheel wheel[WHEELS];
static uint32_t sampled_at, window_at, turn_at, velocity_at;
static unsigned reference_ms, straight_ms, left_ms, right_ms;
static unsigned candidate_mask, observed_directions, votes, left_mask;
static int fault, last_turn, measured_turn, trim_pwm;

void exit_feedback_start(uint32_t now) {
    memset(wheel,0,sizeof wheel);
    for (int i=0;i<WHEELS;++i) wheel[i].last=(uint16_t)__HAL_TIM_GET_COUNTER(encoder[i]);
    sampled_at=window_at=turn_at=velocity_at=now;
    reference_ms=straight_ms=left_ms=right_ms=0;
    candidate_mask=observed_directions=votes=left_mask=0;
    fault=last_turn=measured_turn=trim_pwm=0;
}

/* Calibrate polarity and relative count scale using only straight windows.
   All four channels must agree that the robot is moving consistently. */
static void learn_scale(unsigned dt) {
    reference_ms+=dt;
    int least=0, most=0, sum=0;
    for (int i=0;i<WHEELS;++i) {
        Wheel *w=&wheel[i];
        w->reference+=w->net;
        w->reference_travel+=w->travel;
        int mag=abs(w->reference);
        if (!i || mag<least) least=mag;
        if (mag>most) most=mag;
        sum+=mag;
    }
    if (reference_ms<3U*WINDOW_MS) return;
    if (least<POLARITY_TICKS) {
        if (reference_ms>=500U) fault=1;
        return;
    }
    if (most>2*least+4) { fault=1; return; }
    for (int i=0;i<WHEELS;++i)
        if (10*abs(wheel[i].reference)<9*wheel[i].reference_travel) { fault=1; return; }
    for (int i=0;i<WHEELS;++i)
        wheel[i].gain=sum*GAIN_ONE/(WHEELS*wheel[i].reference);
}

/* Two matching wheels in each group. Across the entire window the faster
   pair must both be rolling forward, with a clear gap to the slower pair. */
static unsigned slower_pair(int *trim) {
    int v[WHEELS], sum=0, peak=0;
    for (int i=0;i<WHEELS;++i) {
        v[i]=wheel[i].gain*wheel[i].net/GAIN_ONE;
        int speed=abs(v[i]);
        if (speed<2 || 10*abs(wheel[i].net)<8*wheel[i].travel) return 0;
        if (speed>peak) peak=speed;
        sum+=v[i];
    }
    int slowest=peak, fastest=-peak, slow_top=-peak, fast_bottom=peak;
    unsigned mask=0U, count=0U;
    for (int i=0;i<WHEELS;++i) {
        if (4*v[i]<sum) {
            mask|=1U<<i;
            ++count;
            if (v[i]<slowest) slowest=v[i];
            if (v[i]>slow_top) slow_top=v[i];
        } else {
            if (v[i]>fastest) fastest=v[i];
            if (v[i]<fast_bottom) fast_bottom=v[i];
        }
    }
    int gap=fast_bottom-slow_top;
    if (count!=2U || fast_bottom<4 || gap<3 || gap*5<peak ||
        (slowest<0 && slow_top>0) || slow_top-slowest>2+peak/3 ||
        fastest-fast_bottom>2+peak/3) return 0U;
    int amount=32*gap/peak;
    *trim=amount>24 ? 24 : amount;
    return mask;
}

static void observe_layout(unsigned slower, int direction) {
    unsigned suggested=direction<0 ? slower : (15U^slower);
    if (suggested!=candidate_mask) {
        left_mask=0U;
        candidate_mask=suggested;
        votes=observed_directions=0U;
    }
    observed_directions|=direction<0 ? 1U : 2U;
    if (votes<3U) ++votes;
    if (votes==3U && observed_directions==3U) left_mask=candidate_mask;
}

void exit_feedback_sample(uint32_t now, int forward_reference, int evidence_side,
                          int applied_left, int applied_right) {
    if (fault) return;
    uint32_t dt=now-sampled_at;
    sampled_at=now;
    if (dt>24U) { fault=1; return; }
    if (evidence_side && last_turn!=evidence_side) last_turn=0;
    int differential=applied_right-applied_left;
    if (evidence_side<0 && differential>=90 && applied_right>=200) {
        left_ms+=dt; last_turn=-1; turn_at=now;
    } else if (evidence_side>0 && differential<=-90 && applied_left>=200) {
        right_ms+=dt; last_turn=1; turn_at=now;
    }
    if (forward_reference && applied_left>=200 && applied_right>=200 && abs(differential)<=48)
        straight_ms+=dt;
    for (int i=0;i<WHEELS;++i) {
        Wheel *w=&wheel[i];
        uint16_t count=(uint16_t)__HAL_TIM_GET_COUNTER(encoder[i]);
        uint16_t wrap=(uint16_t)(count-w->last);
        int delta=wrap<32768U ? (int)wrap : (int)wrap-65536;
        w->last=count;
        if (abs(delta)>(int)(64U*(dt+1U))) { fault=1; return; }
        if (delta) w->moved_at=now;
        w->net+=delta;
        w->travel+=abs(delta);
    }
    unsigned elapsed=now-window_at;
    if (elapsed<WINDOW_MS) return;
    measured_turn=trim_pwm=0;
    if (elapsed<=WINDOW_MS+4U) {
        if (!wheel[0].gain) {
            if (straight_ms==elapsed) learn_scale(elapsed);
        } else {
            int trim=0;
            unsigned slower=slower_pair(&trim);
            int direction=left_ms>=12U && !right_ms ? -1 : (right_ms>=12U && !left_ms ? 1 : 0);
            if (slower && direction) observe_layout(slower,direction);
            if (left_mask && (slower==left_mask || slower==(15U^left_mask))) {
                measured_turn=slower==left_mask ? -1 : 1;
                trim_pwm=trim;
                velocity_at=now;
            }
        }
    }
    for (int i=0;i<WHEELS;++i) wheel[i].net=wheel[i].travel=0;
    window_at=now;
    left_ms=right_ms=straight_ms=0U;
}

int exit_feedback_trim(uint32_t now, int turn_side, uint32_t centered_at) {
    unsigned age=now-velocity_at;
    if (!turn_side || fault || turn_side!=last_turn || turn_side!=measured_turn ||
        now-turn_at>48U || age>=WINDOW_MS || now-centered_at<age+6U) return 0;
    for (int i=0;i<WHEELS;++i)
        if (now-wheel[i].moved_at>=WINDOW_MS) return 0;
    return trim_pwm;
}

int exit_feedback_ready(void) { return !fault && left_mask!=0U; }
