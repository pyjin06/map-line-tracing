#ifndef TELEMETRY37_H
#define TELEMETRY37_H

#include <stdbool.h>
#include <stdint.h>

enum {
    TL37_PERIOD = 10, TL37_SAMPLES = 1900, TL37_EVENTS = 320,
    TL37_FINISH = 1, TL37_TIMER_STOP, TL37_METER_DONE, TL37_METER_ABORT,
    TL37_START = 1, TL37_FINISH_CALL = 2, TL37_END = 4,
    TL37_ENCODER = 8, TL37_ARMED = 16, TL37_DRIVING = 32
};

typedef struct {
    uint32_t ms;
    int16_t req_left, req_right, applied_left, applied_right;
    uint16_t counts[4];
    uint8_t ir, stage, action, flags;
} Trace37;

void tl37_init(const uint32_t uid[3], uint32_t boot, uint32_t reset);
void tl37_begin(uint32_t now, uint8_t mode);
bool tl37_due(uint32_t now, uint8_t stage, uint8_t action, uint8_t flags);
void tl37_record(uint32_t now, Trace37 row, uint8_t stop);
void tl37_cost(uint32_t cycles);
void tl37_fault(unsigned errors);
void tl37_rx(char byte, uint32_t now);
bool tl37_tx_ready(void);
char tl37_tx(void);

#endif
