/* Host-only adapter. The 37 source, its finish path and protected PWM are archival. */
#include "steering35.h"
#include "inference.h"

static struct {
    int kind, action_mode, limit;
    bool require_encoder, command_valid, teacher_override;
    int16_t output[2];
    const AI43Network *net;
    AI43Scratch scratch;
    AI43History history;
    DriveCommand original;
    unsigned flags;
} ai43;

static DriveCommand overlay43(DriveCommand original,uint8_t raw,bool calibrated,const Encoder34 *encoder) {
    ai43.original=original;
    ai43.flags=0;
    if (!ai43.kind) return original;
    int left=ai43.output[0],right=ai43.output[1];
    if (ai43.kind==3||ai43.teacher_override)
        return (DriveCommand){ai43_clamp(left,-399,399),ai43_clamp(right,-399,399),0};
    if (!raw||raw==15U) ai43.flags=AI43_LOST;
    else if (ai43.require_encoder&&(!calibrated||!trusted34(encoder))) ai43.flags=AI43_ENCODER;
    else if (ai43.action_mode==AI43_MIXED&&(reading32(raw).kind==SPLIT32||raw==1U||raw==8U)) ai43.flags=AI43_GATE;
    else if (!ai43.command_valid) ai43.flags=AI43_INVALID;
    if (ai43.flags) return original;
    if (ai43.action_mode==AI43_ARC||ai43.action_mode==AI43_MIXED) {
        int forward=left, differential=right;
        left=forward+differential;
        right=forward-differential;
    } else if (ai43.action_mode==AI43_RESIDUAL) {
        left=original.left+ai43_clamp(left,-ai43.limit,ai43.limit);
        right=original.right+ai43_clamp(right,-ai43.limit,ai43.limit);
    }
    ai43.flags=AI43_RAN;
    return (DriveCommand){ai43_clamp(left,-399,399),ai43_clamp(right,-399,399),original.side};
}

#include "../controller35_host.c"

SIM_EXPORT void sim_ai_select(int kind,int mode,int limit,int encoder) {
    memset(&ai43,0,sizeof(ai43));
    ai43.kind=kind;
    ai43.action_mode=mode;
    ai43.limit=ai43_clamp(limit,0,399);
    ai43.require_encoder=encoder!=0;
}

SIM_EXPORT int sim_ai_calibrate(const int32_t *counts) { return calibrate34(&calibration34,counts); }

SIM_EXPORT void sim_ai_model(const AI43Network *net) { ai43.net=net; }

SIM_EXPORT void sim_ai_record(uint32_t ms,unsigned raw,int sample,int8_t *out) {
    AI43Inputs in={.tick=1000U+ms,.raw=(uint8_t)raw,.local_stage=(uint8_t)local35.stage,
                   .course_phase=(uint8_t)course.phase,.course_healthy=!course.fault,
                   .enc_trusted=calibrated34(&calibration34)&&trusted34(&wheel34),
                   .requested={requested_left,requested_right},.applied={applied_left34,applied_right34},
                   .travel_mm=distance34(&wheel34),.differential_mm=angle34(&wheel34)};
    if (raw>15U) {
        ai43_reset(&ai43.history);
        ai43.command_valid=false;
        return;
    }
    for (unsigned i=0;i<4;++i) {
        in.wheel_mm_s[i]=wheel34.speed[i];
        in.counts[i]=wheel34.total[i];
    }
    ai43_observe(&ai43.history,&in,sample!=0);
    if (!sample) return;
    if (out) for (unsigned i=0;i<AI43_FRAMES;++i)
        memcpy(out+i*AI43_FIELDS,ai43_frame(&ai43.history,i),AI43_FIELDS);
    if (ai43.kind==2)
        ai43.command_valid=ai43_infer(ai43.net,&ai43.scratch,0,&ai43.history,ai43.output);
}

SIM_EXPORT void sim_ai_command(int valid,int first,int second,int teacher) {
    ai43.command_valid=valid!=0;
    ai43.output[0]=(int16_t)ai43_clamp(first,-2048,2048);
    ai43.output[1]=(int16_t)ai43_clamp(second,-2048,2048);
    ai43.teacher_override=teacher!=0;
}

SIM_EXPORT unsigned sim_ai_feedback(int32_t *out) {
    out[0]=ai43.original.left;
    out[1]=ai43.original.right;
    out[2]=wheel34.reason;
    out[3]=calibrated34(&calibration34);
    return ai43.flags;
}

SIM_EXPORT void sim_ai_restart(void) {
    ai43_reset(&ai43.history);
    ai43.command_valid=false;
    ai43.teacher_override=false;
}

SIM_EXPORT int sim_ai_test(const AI43Network *net,const int8_t *x,int16_t *out) {
    return ai43_infer(net,&ai43.scratch,x,0,out);
}

SIM_EXPORT unsigned sim_ai_ram(void) { return sizeof(AI43History)+sizeof(AI43Scratch); }
