"""Exercise launch arming, sensor precedence and odometry fallback in the C loop."""

import json

from controller import ROOT
from controller35 import board35, build35
from controller38 import BASE, BASE_PROFILE, Controller38, build38, experiment
from evaluate import ReversalAudit
from verify35 import connect
from verify33 import OUTPUT, PWM, fields


WORK = ROOT/"tests/out/sim38/fixed"


def corner_input(t):
    if t<58:
        return 15
    if t<63:
        return 14
    if t<750 or t>=818:
        return 6
    return 12 if t<783 else 1


def exercise(libs, settings, *, calibrated=False, freeze_counts_at=None):
    mode = experiment("fixed","test",BASE_PROFILE | settings)
    controller = Controller38(libs,mode.label,selection=mode.selection,tuning=mode.tuning)
    audit = ReversalAudit()
    results = []
    with controller as c, connect(libs,board35("U-TURN")) as original:
        if calibrated:
            c.calibrate((2000,)*4)
        for ms in range(1000):
            count = min(ms,freeze_counts_at) if freeze_counts_at is not None else ms
            counters = tuple((orig+sign*count)&65535 for orig,sign in zip((65530,5,65531,4),(1,-1,1,-1)))
            raw = corner_input(ms)
            a = c.input(ms,raw,counters)
            b = original.input(ms,raw,counters)
            configuration = c.entry_action()
            audit.remember(ms,fields(a,PWM))
            assert not a.invalid_pwm and not a.finish
            if raw in (12,1):
                assert (a.req_left<a.req_right)==(raw==12)
                assert not configuration&131
            results.append((configuration,fields(a,OUTPUT),fields(b,OUTPUT)))
    assert audit.count>0 and audit.minimum>=10 and audit.violations==0
    return results,audit.count


def main():
    libs = {**build35(WORK/"baseline",BASE), **build38(WORK/"experimental")}
    time = dict(first=2,start_cap=280,start_limit=430)
    timed,rev_t = exercise(libs,time)
    assert all(not flags for flags,_,_ in timed[:95])
    assert next(i for i,(flags,_,_) in enumerate(timed) if flags&1)==430
    assert any(flags&128 and out[:2]==(399,399) for flags,out,_ in timed[:430])
    assert timed[431][1][:2]==(280,280)
    assert all(not flags for flags,_,_ in timed[820:])
    odometry = dict(first=3,start_cap=280,start_limit=350)
    healthy,rev_d = exercise(libs,odometry,calibrated=True)
    broken,rev_b = exercise(libs,odometry,calibrated=True,freeze_counts_at=300)
    no_cal,rev_n = exercise(libs,odometry)
    assert any(flags&2 for flags,_,_ in healthy)
    assert not any(flags&2 for flags,_,_ in broken)
    assert all(not flags and output==base for flags,output,base in no_cal)
    assert all(not flags for flags,_,_ in broken[470:])
    details = dict(start_stripe_preserved=True, timed_first_cap_ms=430, maximum_straight_pwm=399,
                   no_launch_after_firm_ir=True, calibrated_odometry_applies=True,
                   stalled_odometry_disables=True, uncalibrated_exact_parity_samples=len(no_cal),
                   reversals=sum((rev_t,rev_d,rev_b,rev_n)),reversal_violations=0)
    (WORK/"fixed_inputs.json").write_text(json.dumps(details,indent=2)+"\n",encoding="utf-8",newline="\n")
    print(json.dumps(details,indent=2))


if __name__=="__main__":
    main()
