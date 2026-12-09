#ifndef RUN_TRACE_H
#define RUN_TRACE_H

#include <stdint.h>

enum {
    TRACE_PERIOD_MS=16,
    TRACE_SAMPLE_ROWS=1536,
    TRACE_EVENT_ROWS=512,
    TRACE_ARMED=1,
    TRACE_CENTER_SEEN=2,
    TRACE_STRIPE_PENDING=4,
    TRACE_MAP_EXPIRED=8,
    TRACE_LEFT_DEADTIME=16,
    TRACE_RIGHT_DEADTIME=32,
    TRACE_TURN_FEEDBACK=64
};

typedef struct {
    int16_t requested_left, requested_right;
    int16_t applied_left, applied_right;
} TraceDrive;

typedef struct {
    uint32_t ms;
    uint16_t encoder[4];
    TraceDrive pwm;
    uint8_t ir, bend, flags;
} TraceRow;

/* Keep regular samples for the lap even when an unstable sensor fills the
   separate, high-resolution history of changes. Both rings retain the tail. */
typedef struct {
    TraceRow *rows;
    uint16_t capacity, count, next;
    uint32_t overwritten;
} TraceRing;

static inline void trace_clear(TraceRing *ring) {
    ring->count=0;
    ring->next=0;
    ring->overwritten=0;
}

static inline void trace_append(TraceRing *ring, const TraceRow *row) {
    ring->rows[ring->next]=*row;
    if (++ring->next==ring->capacity) ring->next=0;
    if (ring->count<ring->capacity) ++ring->count;
    else ++ring->overwritten;
}

static inline const TraceRow *trace_read(const TraceRing *ring, uint16_t ordinal) {
    if (ordinal>=ring->count) return 0;
    unsigned slot=ring->next+ring->capacity-ring->count+ordinal;
    if (slot>=ring->capacity) slot-=ring->capacity;
    return &ring->rows[slot];
}

#endif
