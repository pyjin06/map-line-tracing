#include "lap_log.h"
#include "stm32f1xx_hal.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

volatile LapRecord lap_log[LAP_HISTORY];
volatile uint32_t lap_attempt;
static volatile LapRecord *current;
static uint32_t last_tick;
static unsigned last_sector;
static uint8_t last_no_line;

/* UART output is prepared only when the motors have stopped. */
static uint32_t send_attempt, send_last;
static unsigned send_sector, char_pos, char_count;
static uint8_t send_header;
static char row[112];

static void begin_report(uint32_t first) {
    send_attempt=first;
    send_last=lap_attempt;
    send_sector=char_pos=char_count=0U;
    send_header=1U;
}

void lap_log_start(uint32_t now, uint8_t trained) {
    send_attempt=0U;
    ++lap_attempt;
    current=&lap_log[(lap_attempt-1U)%LAP_HISTORY];
    *current=(LapRecord){.attempt=lap_attempt, .status=LAP_RUNNING, .trained_at_start=trained};
    last_tick=now;
    last_sector=LAP_UNKNOWN;
    last_no_line=0U;
}

/* The filtered sensor reading and sector describe the preceding interval.
   'reverse' is sampled before changing the PWM or stopping the motors. */
static void account_interval(uint32_t now, uint8_t reverse) {
    uint32_t dt=now-last_tick;
    volatile LapSector *s=&current->sector[last_sector];
    s->duration_ms+=dt;
    if (reverse) s->reverse_ms+=dt;
    if (last_no_line) s->no_line_ms+=dt;
    current->elapsed_ms+=dt;
    last_tick=now;
}

void lap_log_sample(uint32_t now, unsigned sector, uint8_t no_line, uint8_t reverse) {
    account_interval(now,reverse);
    last_sector=sector<LAP_SECTORS ? sector : LAP_UNKNOWN;
    last_no_line=no_line;
}

void lap_log_end(uint32_t now, LapStatus status, uint8_t trained, uint8_t reverse) {
    account_interval(now,reverse);
    current->trained_at_end=trained;
    current->status=status;
    begin_report(lap_attempt);
}

static void next_row(void) {
    if (send_header) {
        static const char header[]="\r\nrun,result,trained_start,trained_end,lap_ms,sector,sector_ms,reverse_ms,no_line_ms\r\n";
        memcpy(row,header,sizeof header);
        char_count=sizeof header-1U;
        send_header=0U;
    } else {
        const volatile LapRecord *r=&lap_log[(send_attempt-1U)%LAP_HISTORY];
        const volatile LapSector *s=&r->sector[send_sector];
        int len=snprintf(row,sizeof row,
            "%" PRIu32 ",%s,%u,%u,%" PRIu32 ",%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\r\n",
            r->attempt,r->status==LAP_STRIPE ? "stripe" : "interrupted",
            (unsigned)r->trained_at_start,(unsigned)r->trained_at_end,r->elapsed_ms,
            send_sector,s->duration_ms,s->reverse_ms,s->no_line_ms);
        char_count=len>0 && (unsigned)len<sizeof row ? (unsigned)len : 0U;
        if (++send_sector==LAP_SECTORS) {
            send_sector=0U;
            ++send_attempt;
        }
    }
    char_pos=0U;
}

void lap_log_uart_idle(void) {
    if ((USART1->SR & USART_SR_RXNE) && (uint8_t)USART1->DR=='?' && lap_attempt) {
        uint32_t first=lap_attempt>LAP_HISTORY ? lap_attempt-LAP_HISTORY+1U : 1U;
        begin_report(first);
    }
    if (!send_attempt || !(USART1->SR & USART_SR_TXE)) return;
    if (char_pos==char_count) {
        if (send_attempt>send_last) {
            send_attempt=0U;
            return;
        }
        next_row();
    }
    if (char_pos<char_count) USART1->DR=(uint8_t)row[char_pos++];
}
