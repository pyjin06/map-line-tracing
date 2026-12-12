#include "telemetry37.h"

#include <string.h>

enum { CHUNK_ROWS = 12, MAX_PAYLOAD = 12 + CHUNK_ROWS * sizeof(Trace37) };
_Static_assert(sizeof(Trace37) == 24, "Trace37 wire layout");

static Trace37 samples[TL37_SAMPLES], events[TL37_EVENTS];
static uint16_t sample_count, event_count;
static uint32_t run, started, duration, last_sample, sample_drops, event_drops, peak_cycles;
static uint32_t uid[3], boot_id, reset_flags, uart_errors[4], last_rx;
static uint8_t mode, stop_reason, last_stage, last_action, last_flags;
static bool recording, bad_line;
static char rx[48], tx_type;
static uint8_t tx_payload[MAX_PAYLOAD];
static unsigned rx_size, tx_length, tx_size, tx_at;
static uint32_t tx_crc;

static void clear_io(void) {
    rx_size = tx_size = tx_at = 0;
    bad_line = false;
}

void tl37_init(const uint32_t id[3], uint32_t boot, uint32_t reset) {
    memcpy(uid, id, sizeof(uid));
    boot_id = boot;
    reset_flags = reset;
    run = 0;
    duration = sample_drops = event_drops = peak_cycles = 0;
    sample_count = event_count = 0;
    mode = stop_reason = 0;
    recording = false;
    memset(uart_errors, 0, sizeof(uart_errors));
    clear_io();
}

void tl37_begin(uint32_t now, uint8_t run_mode) {
    if (++run == 0) ++run;
    started = now;
    mode = run_mode;
    stop_reason = 0;
    duration = sample_drops = event_drops = peak_cycles = 0;
    sample_count = event_count = 0;
    last_sample = now - TL37_PERIOD;
    last_stage = last_action = last_flags = 0;
    recording = true;
    clear_io();
}

static uint8_t state_flags(uint8_t flags) {
    return flags & (TL37_ENCODER | TL37_ARMED | TL37_DRIVING);
}

static bool transition(uint8_t stage, uint8_t action, uint8_t flags) {
    return (flags & (TL37_START | TL37_FINISH_CALL | TL37_END)) ||
           stage != last_stage || action != last_action || state_flags(flags) != last_flags;
}

bool tl37_due(uint32_t now, uint8_t stage, uint8_t action, uint8_t flags) {
    return recording && (now - last_sample >= TL37_PERIOD || transition(stage, action, flags));
}

void tl37_record(uint32_t now, Trace37 row, uint8_t stop) {
    if (!recording) return;
    row.ms = now - started;
    if (stop) row.flags |= TL37_END;
    if (now - last_sample >= TL37_PERIOD) {
        if (sample_count < TL37_SAMPLES) samples[sample_count++] = row;
        else ++sample_drops;
        last_sample = now;
    }
    if (transition(row.stage, row.action, row.flags)) {
        // Reserve the last slot for the terminal reason and actual zero output.
        if (event_count < TL37_EVENTS - 1 || stop) events[event_count++] = row;
        else ++event_drops;
    }
    last_stage = row.stage;
    last_action = row.action;
    last_flags = state_flags(row.flags);
    if (stop) {
        duration = row.ms;
        stop_reason = stop;
        recording = false;
    }
}

void tl37_cost(uint32_t cycles) {
    if (cycles > peak_cycles) peak_cycles = cycles;
}

// PE, FE, NE and ORE are the four least significant STM32F1 USART SR bits.
void tl37_fault(unsigned errors) {
    for (unsigned i = 0; i < 4; ++i)
        if (errors & (1U << i)) ++uart_errors[i];
    rx_size = 0;
    bad_line = true;
}

static uint32_t crc_byte(uint32_t crc, uint8_t byte) {
    crc ^= byte;
    for (unsigned bit = 0; bit < 8; ++bit)
        crc = (crc >> 1) ^ ((crc & 1U) ? UINT32_C(0xEDB88320) : 0U);
    return crc;
}

static uint8_t *put32(uint8_t *dst, uint32_t v) {
    for (unsigned i = 0; i < 4; ++i) *dst++ = (uint8_t)(v >> (8U * i));
    return dst;
}

static void packet(char type, const uint8_t *data, unsigned length) {
    tx_at = 0;
    tx_type = type;
    tx_length = length * 2U;
    tx_size = tx_length + 17U;
    tx_crc = crc_byte(UINT32_MAX, (uint8_t)type);
    memcpy(tx_payload, data, length);
}

static uint8_t *identity(uint8_t *dst, uint32_t now) {
    for (unsigned i = 0; i < 3; ++i) dst = put32(dst, uid[i]);
    dst = put32(dst, boot_id);
    dst = put32(dst, now);
    return put32(dst, reset_flags);
}

static void status(uint32_t now, bool ping) {
    uint8_t data[68];
    uint8_t *at = identity(data, now);
    if (!ping) {
        at = put32(at, run);
        at = put32(at, duration);
        at = put32(at, (uint32_t)event_count << 16 | sample_count);
        at = put32(at, sample_drops);
        at = put32(at, event_drops);
        *at++ = mode;
        *at++ = stop_reason;
        *at++ = recording;
        *at++ = TL37_PERIOD;
        for (unsigned i = 0; i < 4; ++i) at = put32(at, uart_errors[i]);
        at = put32(at, peak_cycles);
    }
    packet(ping ? 'P' : 'S', data, (unsigned)(at - data));
}

static const char *decimal(const char *line, uint32_t *value) {
    *value = 0;
    if (*line < '0' || *line > '9') return 0;
    do {
        unsigned digit = (unsigned)(*line++ - '0');
        if (*value > (UINT32_MAX - digit) / 10U) return 0;
        *value = *value * 10U + digit;
    } while (*line >= '0' && *line <= '9');
    return line;
}

static void read_chunk(const char *line) {
    uint8_t data[MAX_PAYLOAD];
    uint32_t want, offset;
    const char *next = decimal(line, &want);
    if (!next || *next != ' ') return;
    next = decimal(next + 1, &offset);
    if (!next || *next) return;
    if (want != run || !stop_reason || offset >= (uint32_t)sample_count + event_count) {
        data[0] = !stop_reason ? 1 : want != run ? 2 : 3;
        packet('E', data, 1);
        return;
    }
    unsigned count = sample_count + event_count - offset;
    if (count > CHUNK_ROWS) count = CHUNK_ROWS;
    uint8_t *at = put32(put32(put32(data, boot_id), run), offset);
    for (unsigned i = 0; i < count; ++i) {
        unsigned row = offset + i;
        const Trace37 *source = row < sample_count ? &samples[row] : &events[row - sample_count];
        memcpy(at, source, sizeof(*source));
        at += sizeof(*source);
    }
    packet('D', data, (unsigned)(at - data));
}

void tl37_rx(char byte, uint32_t now) {
    if (recording) return;
    if (now - last_rx > 200) {
        rx_size = 0;
        bad_line = false;
    }
    last_rx = now;
    if (byte == '\n') {
        rx[rx_size] = 0;
        if (!bad_line && !tl37_tx_ready()) {
            if (!strcmp(rx, "PING")) status(now, true);
            else if (!strcmp(rx, "STATUS")) status(now, false);
            else if (!strncmp(rx, "READ ", 5)) read_chunk(rx + 5);
        }
        rx_size = 0;
        bad_line = false;
    } else if (byte != '\r') {
        if (byte < 32 || byte > 126 || rx_size >= sizeof(rx) - 1) bad_line = true;
        else rx[rx_size++] = byte;
    }
}

bool tl37_tx_ready(void) { return tx_at < tx_size; }

char tl37_tx(void) {
    static const char prefix[] = "\nT37 ";
    static const char digits[] = "0123456789abcdef";
    unsigned at = tx_at++;
    if (at < 5) return prefix[at];
    if (at == 5) return tx_type;
    if (at == 6) return ' ';
    at -= 7;
    if (at < tx_length) {
        uint8_t byte = tx_payload[at / 2U];
        if (at & 1U) return digits[byte & 15U];
        tx_crc = crc_byte(tx_crc, byte);
        return digits[byte >> 4];
    }
    at -= tx_length;
    if (!at) return ' ';
    if (at <= 8) return digits[((tx_crc ^ UINT32_MAX) >> ((8U-at)*4U)) & 15U];
    return '\n';
}
