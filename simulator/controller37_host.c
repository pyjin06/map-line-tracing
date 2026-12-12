#include "controller35_host.c"

SIM_EXPORT void sim_trace_rx(unsigned byte, uint32_t now) { tl37_rx((char)byte,now); }
SIM_EXPORT int sim_trace_tx(void) { return tl37_tx_ready() ? (unsigned char)tl37_tx() : -1; }
SIM_EXPORT void sim_trace_fault(unsigned errors) { tl37_fault(errors); }
SIM_EXPORT void sim_trace_boot(uint32_t id, uint32_t flags) {
    const uint32_t uid[]={1,2,3};
    tl37_init(uid,id,flags);
}

SIM_EXPORT void sim_trace_overflow(void) {
    tl37_begin(0,0);
    for (uint32_t t=0; t<=20000; ++t) {
        Trace37 row={.ir=6,.stage=t&1U};
        if (tl37_due(t,row.stage,row.action,row.flags)) tl37_record(t,row,0);
    }
    tl37_record(20001,(Trace37){.ir=6},TL37_TIMER_STOP);
}
