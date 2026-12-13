/* Host-only speed overlay. The archive's firmware compiles without this file. */
#include "steering35.h"

static struct {
    int limit, boost, middle;
    int extra, applied, oracle_left, oracle_right;
    bool oracle;
    uint32_t ramp_at;
} map41;

static DriveCommand map_drive41(DriveCommand cmd, uint8_t raw, uint32_t now, unsigned action) {
    Reading32 r = reading32(raw);
    map41.applied = 0;
    if (map41.oracle) return (DriveCommand){map41.oracle_left,map41.oracle_right,0};
    if (map41.limit >= 0 && raw != 15 && r.kind != SPLIT32 && r.kind != WIDE32 && r.kind != LOST32) {
        int outside = cmd.left > cmd.right ? cmd.left : cmd.right;
        int excess = outside - map41.limit;
        if (excess > 0) {
            if (cmd.left > 0) cmd.left = cmd.left > excess ? cmd.left - excess : 0;
            if (cmd.right > 0) cmd.right = cmd.right > excess ? cmd.right - excess : 0;
            map41.applied |= 1;
        }
    }
    bool can_boost = raw == 6 && !cmd.side && cmd.left == cmd.right && cmd.left >= 350 &&
                     !(action & (R35_HOLD | R35_LOCAL | R35_BRAKE)) && map41.boost > cmd.left;
    if (!can_boost) {
        map41.extra = 0;
        map41.ramp_at = now;
    } else {
        int allowed = map41.boost - cmd.left;
        if (now - map41.ramp_at >= 12U) {
            map41.extra += 6;
            map41.ramp_at = now;
        }
        if (map41.extra > allowed) map41.extra = allowed;
        cmd.left += map41.extra;
        cmd.right += map41.extra;
        if (map41.extra) map41.applied |= 2;
    }
    return cmd;
}

#include "controller35_host.c"

SIM_EXPORT void sim_map41(int limit, int boost, int middle) {
    map41.limit = limit;
    map41.boost = boost;
    map41.middle = middle;
    map41.applied = 0;
}

SIM_EXPORT unsigned sim_map_action41(void) { return (unsigned)map41.applied; }

SIM_EXPORT void sim_oracle41(int enabled, int left, int right) {
    map41.oracle = enabled != 0;
    map41.oracle_left = left;
    map41.oracle_right = right;
}

SIM_EXPORT void sim_odom41(int32_t *out) {
    out[0] = distance34(&wheel34);
    out[1] = trusted34(&wheel34) && calibrated34(&calibration34);
}

SIM_EXPORT int sim_calibrate41(const int32_t *counts) { return calibrate34(&calibration34,counts); }
