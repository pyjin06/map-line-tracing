"""Fixed-input checks for the mock archive and the map override."""

import json
import ctypes as ct

from controller import ROOT
from controller35 import Controller35, board35, build35
from controller41 import BASE41, Controller41, build41, map_candidate
from evaluate import ReversalAudit
from handoff41 import json_out
from map_speed41 import Profile41, SpeedPlan
from track import Track
from verify33 import OUTPUT, PWM, fields


def replay(libraries,setting):
    a,b=board35("U-TURN"),map_candidate("map-check")
    baseline=Controller35(libraries,a.label,selection=a.selection)
    tested=Controller41(libraries,b.label,selection=b.selection)
    audit=ReversalAudit()
    hits=0
    compared=0
    raw_pattern=([15]*42+[6]*300+[4]*16+[12]*28+[8]*26+[0]*26+[9]*8+[5]*9+
                 [6]*300+[2]*17+[3]*23+[1]*27+[6]*80+[15]*24)
    with baseline as old,tested as new:
        for t,raw in enumerate(raw_pattern):
            new.limit(*setting)
            s=old.input(t,raw,(0,0,0,0))
            n=new.input(t,raw,(0,0,0,0))
            assert not n.invalid_pwm and s.finish==n.finish
            markers=new.action()
            if setting==(-1,0,-1000):
                assert not markers and fields(s,OUTPUT)==fields(n,OUTPUT)
                compared+=1
            if raw in (0,5,9,15):
                assert not markers and (n.req_left,n.req_right)==(s.req_left,s.req_right)
            if markers&1:
                for original,capped in ((s.req_left,n.req_left),(s.req_right,n.req_right)):
                    assert capped==original if original<0 else 0<=capped<=original
                assert (n.req_left-n.req_right)*(s.req_left-s.req_right)>=0
            if markers&2:
                assert raw==6 and n.req_left==n.req_right<=399 and n.req_left>s.req_left
            hits+=bool(markers)
            audit.remember(t,fields(n,PWM))
    assert not audit.violations
    return dict(intervention_ticks=hits,existing_output_parity=compared,reversals=audit.count)


def compare_reversal(libs):
    # Mirror the 40 rule against the C protected_pwm path using the same
    # requested stream, including cancellation during the off interval.
    state=[[0,0,-100] for _ in range(2)]
    mode=board35("U-TURN")
    same=0
    audit=ReversalAudit()
    commands=[]
    for duration,left,right in ((15,399,280),(3,-310,-399),(2,399,280),(12,-399,-399),
                                (5,0,0),(12,399,399),(11,0,0),(15,-200,-200),(17,399,0)):
        commands.extend([(left,right)]*duration)
    with Controller35(libs,mode.label,selection=mode.selection) as controller:
        drive=controller.library.sim_test_drive
        drive.argtypes=(ct.c_uint32,ct.c_int,ct.c_int,ct.POINTER(ct.c_int))
        out=(ct.c_int*5)()
        for ms,(left,right) in enumerate(commands):
            expected=[]
            for i,pwm in enumerate((left,right)):
                sign,previous,off_at=state[i]
                applied=0 if pwm*sign<0 and (previous or ms-off_at<10) else pwm
                if not applied and previous:
                    off_at=ms
                if applied:
                    sign=1 if applied>0 else -1
                state[i]=[sign,applied,off_at]
                expected.extend([applied,applied])
            drive(ms,left,right,out)
            assert not out[4] and expected==list(out[:4])
            audit.remember(ms,out[:4])
            same+=1
    assert not audit.violations and audit.minimum==10
    return dict(equal_applied_samples=same,c_channel_reversals=audit.count,minimum_off_ms=audit.minimum)


def main():
    p=ROOT/"tests/out/sim41/fixed"
    libs={**build35(p/"base",BASE41),**build41(p/"test")}
    trials={name:replay(libs,settings) for name,settings in (
        ("unavailable",(-1,0,-1000)),("brake",(280,0,-1000)),("boost",(-1,399,-1000)))}
    assert trials["unavailable"]["existing_output_parity"]>800
    assert all(trials[n]["intervention_ticks"] for n in ("brake","boost"))
    profile=Profile41(Track(ROOT/"track_model"))
    d=SpeedPlan("nominal",1.23,399)
    assert profile.lookup(d,None)==profile.lookup(d,100,101)==(-1,0,-1000)
    for s in range(0,4387,10):
        assert profile.lookup(d,s,50)[0]<=profile.lookup(d,s)[0]
    evidence=dict(reversal_violations=0,exact_fail_open=True,range_minimum_check=True,fixed_inputs=trials,
                  oracle40_fixed_pwm_protection=compare_reversal(libs))
    json_out(ROOT/"results/sim41/verification.json",evidence)
    print(json.dumps(evidence,indent=2))


if __name__=="__main__":
    main()
