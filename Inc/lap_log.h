#ifndef LAP_LOG_H
#define LAP_LOG_H

#include <stdint.h>

/* 0..5 are the number of CCW bend landmarks confirmed by encoder_pace.
   Once the map observer loses confidence, times go into UNKNOWN instead. */
enum { LAP_UNKNOWN = 6, LAP_SECTORS = 7, LAP_HISTORY = 4 };
typedef enum { LAP_EMPTY, LAP_RUNNING, LAP_STRIPE, LAP_INTERRUPTED } LapStatus;

typedef struct {
    uint32_t duration_ms;
    uint32_t reverse_ms;
    uint32_t no_line_ms;
} LapSector;

typedef struct {
    uint32_t attempt;
    uint32_t elapsed_ms;
    LapStatus status;
    uint8_t trained_at_start;
    uint8_t trained_at_end;
    LapSector sector[LAP_SECTORS];
} LapRecord;

/* Available in CubeIDE Expressions after stopping, without restarting. */
extern volatile LapRecord lap_log[LAP_HISTORY];
extern volatile uint32_t lap_attempt;

void lap_log_start(uint32_t now, uint8_t trained);
void lap_log_sample(uint32_t now, unsigned sector, uint8_t no_line, uint8_t reverse);
void lap_log_end(uint32_t now, LapStatus status, uint8_t trained, uint8_t reverse);
void lap_log_uart_idle(void);

#endif
