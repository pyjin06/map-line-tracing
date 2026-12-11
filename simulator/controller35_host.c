#include "controller34_host.c"

typedef struct {
    EncoderSample34 base;
    int history, stable_cap, center_ms, local_state, local_side, local_action, local_entries;
    int hold_ms, brake_ms, assist_ms, local_ms, page, map_anchor_mm, odom_anchor_mm;
} RaceSample35;

#ifdef OPTIMIZE35
SIM_EXPORT void sim_configure35(const int *v) {
    hybrid_profile35=(Hybrid35){.pace={v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8],v[9],v[10]},
        .features=v[11],.confirm_ms=v[12],.hold_ms=v[13],.entry_ms=v[14],.turn_ms=v[15],
        .exit_ms=v[16],.recovery_ms=v[17],.speed_mm_s=v[18],.release_mm=v[19]};
}
#endif

SIM_EXPORT void sim_race_step(uint32_t ms, unsigned ir, unsigned keys, int running,
                             const uint16_t *counts, RaceSample35 *out) {
    sim_encoder_step(ms,ir,keys,running,counts,&out->base);
    out->history=adaptive_state.score;
    out->stable_cap=adaptive_state.output_cap;
    out->center_ms=adaptive_state.initialized && adaptive_state.previous==6 ? (int)(mock_tick-adaptive_state.center_at) : 0;
    out->map_anchor_mm=estimator34.anchor_map_mm;
    out->odom_anchor_mm=estimator34.anchor_mm;
#if defined(FIELD35_HOST)
    out->page=panel.page;
    out->local_state=local35.stage;
    out->local_side=local35.side;
    out->local_action=(int)race_diag35.previous;
    out->local_entries=local35.entries;
    out->hold_ms=(int)race_diag35.hold_ms;
    out->brake_ms=(int)race_diag35.brake_ms;
    out->assist_ms=(int)race_diag35.assist_ms;
    out->local_ms=(int)race_diag35.local_ms;
#endif
}
