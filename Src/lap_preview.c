#include "lap_preview.h"

enum { LANDMARK_CAPACITY=64, TURN_SCORE=24, STRAIGHT_SCORE=48 };
typedef enum { STRAIGHT, LEFT, RIGHT, UNKNOWN } Shape;
typedef enum { IDLE, LEARNING, REPLAYING } Mode;
typedef struct {
    uint32_t distance;
    Shape shape;
} Landmark;

/* Distances are recorded at confirmation, so matching and learning have
   the same IR latency. The caller owns all motor and timer decisions. */
static Landmark lap[LANDMARK_CAPACITY];
static unsigned count, index_in_lap;
static uint32_t lap_length, anchor, last_distance;
static Mode mode;
static Shape current;
static int votes[3], outer_votes[3];
static uint32_t loss_since, last_sample_at, last_move_at;
static uint8_t losing, sampled;

static void clear_votes(void) {
    for (int i=0; i<3; ++i) {
        votes[i]=0;
        outer_votes[i]=0;
    }
}

static Shape footprint(uint8_t mask) {
    switch (mask) {
    case 6U: return STRAIGHT;
    case 4U: case 8U: case 12U: case 14U: return LEFT;
    case 2U: case 1U: case 3U: case 7U: return RIGHT;
    default: return UNKNOWN;
    }
}

static Shape observe(uint8_t raw, uint8_t filtered) {
    Shape a=footprint(raw), b=footprint(filtered);
    if (a==UNKNOWN || b==UNKNOWN || (raw & filtered)==0U) return UNKNOWN;
    if (a==b || b==STRAIGHT) return a;
    return a==STRAIGHT ? b : UNKNOWN;
}

/* At 2 ms per sample a bend needs at least eight strong observations or a
   mixture of inner and outer readings including three matching outer hits.
   A straight needs at least 48 ms of centered evidence. */
static Shape debounced_shape(Shape observed, int outer) {
    for (int i=0; i<3; ++i) {
        if ((Shape)i==observed) {
            int gain=observed==STRAIGHT ? 2 : (outer ? 3 : 1);
            votes[i]+=gain;
            if (votes[i]>STRAIGHT_SCORE) votes[i]=STRAIGHT_SCORE;
            if (outer && outer_votes[i]<3) ++outer_votes[i];
        } else {
            votes[i]=votes[i]>2 ? votes[i]-2 : 0;
            if (!votes[i]) outer_votes[i]=0;
        }
    }
    if (observed==UNKNOWN) return UNKNOWN;
    if (observed==STRAIGHT) return votes[STRAIGHT]>=STRAIGHT_SCORE ? STRAIGHT : UNKNOWN;
    return outer && outer_votes[observed]>=3 && votes[observed]>=TURN_SCORE ? observed : UNKNOWN;
}

static uint32_t segment_length(void) {
    uint32_t end=index_in_lap+1U<count ? lap[index_in_lap+1U].distance : lap_length;
    return end-lap[index_in_lap].distance;
}

/* Allow local wheel slip and a small fraction of a lap for difference in
   sensor latency; never accept a landmark more than half a segment away. */
static uint32_t tolerance(uint32_t length) {
    uint32_t margin=length/4U+lap_length/250U+1U;
    uint32_t maximum=length/2U+1U;
    return margin<maximum ? margin : maximum;
}

static void accept_shape(Shape shape, uint32_t distance) {
    if (current==UNKNOWN && shape!=STRAIGHT) {
        preview_disable();
        return;
    }
    if (mode==LEARNING) {
        if (count==LANDMARK_CAPACITY || (count && distance<=lap[count-1U].distance)) {
            preview_disable();
            return;
        }
        lap[count].shape=shape;
        lap[count].distance=count ? distance : 0U;
        ++count;
    } else if (current!=UNKNOWN) {
        uint32_t length=segment_length();
        uint32_t progress=distance-anchor;
        uint32_t error=progress>length ? progress-length : length-progress;
        if (index_in_lap+1U>=count || lap[index_in_lap+1U].shape!=shape ||
            error>tolerance(length)) {
            preview_disable();
            return;
        }
        ++index_in_lap;
        anchor=distance;
    }
    current=shape;
    clear_votes();
}

void preview_start(void) {
    mode=lap_length ? REPLAYING : LEARNING;
    if (mode==LEARNING) count=0U;
    index_in_lap=0U;
    last_distance=0U;
    anchor=0U;
    losing=0U;
    sampled=0U;
    current=UNKNOWN;
    clear_votes();
}

PreviewHint preview_sample(uint32_t now, uint32_t distance, uint8_t raw, uint8_t filtered) {
    if (mode==IDLE) return PREVIEW_NONE;
    if (distance<last_distance) {
        preview_disable();
        return PREVIEW_NONE;
    }
    if (!sampled || distance!=last_distance) last_move_at=now;
    sampled=1U;
    last_sample_at=now;
    last_distance=distance;
    if (now-last_move_at>=320U) {
        preview_disable();
        return PREVIEW_NONE;
    }
    Shape observed=observe(raw,filtered);
    if (observed==UNKNOWN) {
        if (!losing) loss_since=now;
        losing=1U;
        if (now-loss_since>=64U) preview_disable();
    } else {
        losing=0U;
    }
    if (mode==IDLE) return PREVIEW_NONE;
    Shape stable=debounced_shape(observed,(raw & filtered & 9U)!=0U);
    if (stable!=UNKNOWN && stable!=current) accept_shape(stable,distance);
    if (mode!=REPLAYING) return PREVIEW_NONE;

    uint32_t length=segment_length();
    uint32_t progress=distance-anchor;
    if (progress>length && progress-length>tolerance(length)) {
        preview_disable(); /* Missed the expected landmark or finish. */
        return PREVIEW_NONE;
    }
    if (current!=STRAIGHT || observed==UNKNOWN || now-last_move_at>=96U) return PREVIEW_NONE;
    uint32_t remaining=progress<length ? length-progress : 0U;
    uint32_t ahead=length/4U+1U;
    if (ahead>lap_length/48U+1U) ahead=lap_length/48U+1U;
    if (remaining<=ahead) {
        if (index_in_lap+1U>=count) return PREVIEW_NONE;
        Shape next=lap[index_in_lap+1U].shape;
        Shape opposite=next==LEFT ? RIGHT : LEFT;
        if ((observed!=STRAIGHT && observed!=next) || votes[opposite]) return PREVIEW_NONE;
        return next==LEFT ? PREVIEW_LEFT : PREVIEW_RIGHT;
    }
    if (observed==STRAIGHT && !votes[LEFT] && !votes[RIGHT] && length>=lap_length/30U)
        return PREVIEW_FAST;
    return PREVIEW_NONE;
}

void preview_finish(void) {
    /* The edge of the finish stripe may produce a few split readings
       before the caller confirms all four sensors. */
    int finish_visible=!losing || last_sample_at-loss_since<=12U;
    if (mode==LEARNING && current==STRAIGHT && finish_visible && count>=5U && last_distance) {
        unsigned bends=0U, straights=0U;
        for (unsigned i=0; i<count; ++i) {
            uint32_t end=i+1U<count ? lap[i+1U].distance : last_distance;
            /* Reject stacked detections and an unfinished final straight. */
            if (end-lap[i].distance<=last_distance/600U) {
                preview_disable();
                return;
            }
            if (lap[i].shape==STRAIGHT) ++straights;
            else ++bends;
        }
        if (bends>=2U && straights>=2U) lap_length=last_distance;
    }
    preview_disable();
}

void preview_disable(void) {
    mode=IDLE;
}

int preview_trained(void) {
    return lap_length!=0U;
}
