#ifndef LOCALIZATION43_H
#define LOCALIZATION43_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) && defined(LOC43_BUILD)
#define LOC43_API __declspec(dllexport)
#elif defined(LOC43_BUILD)
#define LOC43_API __attribute__((visibility("default")))
#else
#define LOC43_API
#endif

enum { L43_DR, L43_DAMPED, L43_MATCH, L43_SIGMA, L43_PARTICLE, L43_ROUTE };
enum { L43_OK=1, L43_ENCODER=2, L43_AMBIGUOUS=4, L43_MISMATCH=8,
       L43_JUMP=16, L43_OFF=32, L43_ORDER=64, L43_RESAMPLED=128, L43_LANDMARK=256 };

typedef struct {
    int16_t x10, y10, h10000, k100000;
} Node43;

typedef struct {
    const Node43 *line;
    const uint16_t *rows, *runs;
    const float *landmarks;
    const int8_t *directions;
    int width, height, nodes, marks;
    float length, step, tape_width;
} Map43;

typedef struct {
    int method, period, count, history, landmarks, compact;
    float mpp, track_width, turn_eff, slip, yaw_tau, front, pitch, radius;
    float initial_s, initial_e, initial_h, prior_s, seed_phase, miss_limit;
    uint32_t seed;
} Config43;

typedef struct {
    uint32_t ms;
    uint16_t counters[4];
    int16_t req_left, req_right, pwm_left, pwm_right;
    uint8_t ir, padding[3];
} Frame43;

typedef struct {
    uint32_t ms, flags;
    float s, e, h, x, y, yaw, v, diff, left, right, sigma_s, sigma_e, sigma_h;
    float lower, upper, confidence, mismatch, ess, alternative, odo_s;
    uint32_t updates, probes, draws, faults, resamples, landmarks;
} Fix43;

LOC43_API size_t loc43_bytes(unsigned count);
LOC43_API int loc43_init(void *memory, const Map43 *map, const Config43 *cfg, const int32_t *meter);
LOC43_API int loc43_step(void *memory, const Frame43 *frame, Fix43 *fix);
LOC43_API size_t loc43_batch(void *memory, const Frame43 *frames, size_t n, Fix43 *out);

#endif
