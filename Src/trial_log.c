#include "trial_log.h"
#include "stm32f1xx_hal.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

volatile TrialRecord trial_log[TRIAL_HISTORY];
volatile uint32_t trial_attempt;
static volatile TrialRecord *active;
static uint32_t last_tick;
static int last_no_line;
static unsigned retained;

static unsigned send_slot, remaining, pending_header, pos, length;
static char row[112];

static void queue_report(unsigned count) {
    send_slot=(trial_attempt-count)%TRIAL_HISTORY;
    remaining=count;
    pending_header=1U;
    pos=length=0U;
}

void trial_log_start(uint32_t now, unsigned mode, int x) {
    if (active) active->result=TRIAL_INTERRUPTED;
    remaining=pending_header=pos=length=0U;
    active=&trial_log[trial_attempt%TRIAL_HISTORY];
    ++trial_attempt;
    if (retained<TRIAL_HISTORY) ++retained;
    *active=(TrialRecord){.run=trial_attempt, .method=mode, .x=x, .result=TRIAL_RUNNING};
    last_tick=now;
    last_no_line=0;
}

static void account_interval(uint32_t now, int reversing) {
    uint32_t dt=now-last_tick;
    active->lap_ms+=dt;
    if (reversing) active->reverse_ms+=dt;
    if (last_no_line) active->no_line_ms+=dt;
    last_tick=now;
}

void trial_log_sample(uint32_t now, int no_line, int reversing) {
    if (!active) return;
    account_interval(now,reversing);
    last_no_line=no_line;
}

void trial_log_end(uint32_t now, int stripe, int reversing, uint32_t corrections) {
    if (!active) return;
    account_interval(now,reversing);
    active->exit_corrections=corrections;
    active->result=stripe ? TRIAL_STRIPE : TRIAL_INTERRUPTED;
    active=NULL;
    queue_report(1U);
}

static void prepare_row(void) {
    if (pending_header) {
        /* A run may have interrupted the last UART line; reestablish a boundary. */
        static const char header[]="\r\nrun,method,x,result,lap_ms,reverse_ms,no_line_ms,exit_corrections\r\n";
        memcpy(row,header,sizeof header);
        length=sizeof header-1U;
        pending_header=0U;
    } else {
        const volatile TrialRecord *r=&trial_log[send_slot];
        int n=snprintf(row,sizeof row,
            "%" PRIu32 ",%u,%d,%s,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\r\n",
            r->run,r->method,r->x,r->result==TRIAL_STRIPE ? "stripe" : "interrupted",
            r->lap_ms,r->reverse_ms,r->no_line_ms,r->exit_corrections);
        length=n>0 && (unsigned)n<sizeof row ? (unsigned)n : 0U;
        send_slot=(send_slot+1U)%TRIAL_HISTORY;
        --remaining;
    }
    pos=0U;
}

void trial_log_uart_idle(void) {
    if (active) return;
    uint32_t flags=USART1->SR;
    if (flags & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t cmd=(uint8_t)USART1->DR;
        if ((flags & USART_SR_RXNE) && cmd=='?' && retained)
            queue_report(retained);
    }
    if (!(flags & USART_SR_TXE)) return;
    if (pos==length) {
        if (!remaining && !pending_header) return;
        prepare_row();
    }
    if (pos<length) USART1->DR=(uint8_t)row[pos++];
}
