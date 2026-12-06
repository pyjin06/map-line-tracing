#ifndef TRIAL_LOG_H
#define TRIAL_LOG_H

#include <stdint.h>

enum { TRIAL_HISTORY = 8 };
typedef enum { TRIAL_EMPTY, TRIAL_RUNNING, TRIAL_STRIPE, TRIAL_INTERRUPTED } TrialResult;
typedef struct {
    uint32_t run, lap_ms, reverse_ms, no_line_ms, exit_corrections;
    unsigned method;
    int x;
    TrialResult result;
} TrialRecord;

/* The latest record is trial_log[(trial_attempt-1)%TRIAL_HISTORY]. */
extern volatile TrialRecord trial_log[TRIAL_HISTORY];
extern volatile uint32_t trial_attempt;

void trial_log_start(uint32_t now, unsigned mode, int x);
/* no_line is the new filtered reading; reversing is the PWM applied
   during the interval that just ended, before changing motor outputs. */
void trial_log_sample(uint32_t now, int no_line, int reversing);
void trial_log_end(uint32_t now, int stripe, int reversing, uint32_t corrections);
void trial_log_uart_idle(void);

#endif
