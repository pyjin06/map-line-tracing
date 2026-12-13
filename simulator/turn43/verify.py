"""Fixed-input native C regression, finish and reversal tests for 43-TURN."""

import argparse
from dataclasses import replace
import json
from pathlib import Path
import random
import subprocess

from controller34 import simulate_meter
from controller35 import Controller35, board35
from evaluate import ReversalAudit
from handoff41 import json_out, read_csv

from .bridge import APPLIED, CENTER, ENCODER, IR, JOINT, LOST, OPPOSITE, PERSIST, READ, STRONG, ControllerTurn, Policy, Setup
from .lap import BASE, OUT, ROOT, WORK, actual_channels, libraries
from .study import digest


SCALE=(2000,2000,2000,2000)
ACTIVE=1
FALLBACK=2
OPPOSITE_RELEASE=4
EXPIRED=8
PROTECTED=64
NATIVE_MODES=("BC300","U-TURN","ENC-L","ADAPTIVE")


def program(seed):
    rng=random.Random(seed)
    # Includes pre-arm stripe, paired edges, short center and loss, split bits,
    # delayed opposite evidence, extended lost, 16-bit wrap, and rearmed finish.
    patterns=[(15,12),(6,180),(8,35),(6,5),(8,12),(0,3),(10,6),(6,16),(1,36),(6,49),
              (12,10),(3,18),(0,55),(6,60)]
    bits=(0,1,2,3,4,5,6,7,8,9,10,11,12,13,14)
    patterns.extend((rng.choice(bits),rng.randint(1,65)) for _ in range(31))
    patterns.extend(((8,20),(15,1),(1,50)))
    return [raw for raw,hold in patterns for _ in range(hold)]


def wheel_counts(t,break_at=None):
    # Start near both wrap edges. An asymmetry persists for full turns and is
    # still driven solely by this fixture's artificial counter stream.
    l=(6*t+min(t,250))//4
    r=(6*t+2*max(0,t-192))//4
    if break_at is not None and t>=break_at:
        # High front deltas without an equal rear move invalidate the mapping.
        return (l-8,-r+8,l-8+700*(t-break_at+1),-r+8-700*(t-break_at+1))
    return (l-8,-r+8,l-8,-r+8)


def view(sample):
    return (sample.req_left,sample.req_right,*actual_channels(sample),sample.finish,sample.local_state)


def drive_test(libs, roster):
    compared=0
    count=0
    minimum=2**31
    finishes=0
    case_rows=[]
    zero=[Policy(f"A0-{start}","A",Setup(start=start)) for start in range(4)]
    tested=[*map(Policy,NATIVE_MODES),*zero,*[p for p in roster if p.family!="reference"]]
    for policy in tested:
        live=policy.family!="reference" and policy.setup.hold_ms>0
        watched=[0,0,0]
        for calibrated in (False,True):
            for seed in (431,432,433):
                seq=program(seed)
                audit=ReversalAudit()
                with ControllerTurn(libs,policy.name,selection=policy.candidate.selection) as target, \
                     Controller35(libs,policy.board,selection=board35(policy.board).selection) as ref:
                    target.configure(policy)
                    tick=0
                    if calibrated and policy.board=="ENC-L":
                        # Use the archived panel's exact 1m entry on both sides.
                        meter=((65528,8,65528,8),SCALE)
                        tick=simulate_meter(ref,*meter)
                        assert simulate_meter(target,*meter)==tick
                    elif calibrated:
                        target.calibrate(SCALE)
                    closed=0
                    previous_used=0
                    previous_phase=0
                    for offset,raw in enumerate(seq):
                        counts=tuple(v&65535 for v in wheel_counts(offset,460 if seed==433 else None))
                        a=target.input(tick+offset,raw,counts)
                        b=ref.input(tick+offset,raw,counts)
                        if not live:
                            assert view(a)==view(b),(policy.name,seed,calibrated,offset,view(a),view(b))
                            compared+=1
                        assert a.finish==b.finish,(policy.name,seed,offset,raw)
                        if a.finish and not closed:
                            assert raw==15 and offset==len(seq)-51 and not any(actual_channels(a))
                            finishes+=1
                            closed=1
                        if closed:
                            assert a.turn_flags==a.turn_state==0 and not any(actual_channels(a))
                        ch=actual_channels(a)
                        assert max(map(abs,ch+(a.req_left,a.req_right)))<=399
                        audit.remember(offset,ch)
                        watched[0]+=bool(a.turn_flags&ACTIVE)
                        watched[1]+=bool(a.turn_flags&FALLBACK)
                        if a.turn_flags&PROTECTED and previous_phase==a.turn_state and previous_phase>=2:
                            assert a.true_applied_ms==previous_used,(policy.name,offset)
                            watched[2]+=1
                        previous_used,previous_phase=a.true_applied_ms,a.turn_state
                    assert not audit.violations and closed==1
                    count+=audit.count
                    if audit.minimum is not None:
                        minimum=min(minimum,audit.minimum)
                    for dt in range(1,26):
                        target.input(tick+len(seq)+dt,6,counts,running=False)
                    reset=target.input(tick+len(seq)+26,6,counts)
                    assert reset.finish==1
                    assert reset.diag_finish==reset.turn_state==reset.turn_side==reset.true_applied_ms==0
                    if live:
                        assert target.input(tick+len(seq)+27,8,counts).turn_state!=0
        if live:
            assert watched[0]>0,(policy.name,"Overlay not exercised")
        case_rows.append(dict(mode=policy.name,active_ticks=watched[0],fallback_ticks=watched[1],
                              held_timer_ticks=watched[2]))
    assert minimum==10 and count>0 and any(r["held_timer_ticks"]>0 for r in case_rows)
    return dict(baseline_exact_ticks=compared,finish_parity_and_reset_runs=finishes,
                native_reversals=count,minimum_off_ms=minimum,violations=0,mode_coverage=case_rows)


def fixed_events(libs):
    def execute(setup,trail,calibrated=False,break_at=None):
        policy=Policy("event-fixture","diagnostic",setup)
        with ControllerTurn(libs,policy.name,selection=policy.candidate.selection) as c:
            c.configure(policy)
            if calibrated:
                c.calibrate(SCALE)
            result=[]
            for t,raw in enumerate([6]*184+trail):
                a=c.input(t,raw,tuple(v&65535 for v in wheel_counts(t,break_at)))
                assert not a.finish
                result.append((a.turn_state,a.turn_flags,a.req_left,a.req_right,a.true_applied_ms,a.healthy))
            return result[184:]

    common=Setup(start=IR,hold_ms=32,maximum_ms=80,mask=CENTER|LOST|OPPOSITE,confirm_ms=0,profile=READ)
    a=execute(replace(common,break_rule=STRONG),[8]*13+[1]*28)
    assert a[13][0]==0 and a[13][1]&OPPOSITE_RELEASE and a[13][2]>a[13][3]
    b=execute(replace(common,break_rule=PERSIST,opposite_ms=9),[8]*12+[2]*20)
    assert all(row[0]==2 and row[1]&ACTIVE for row in b[12:21])
    assert b[21][0]==0 and b[21][1]&OPPOSITE_RELEASE
    d=execute(replace(common,hold_ms=12,state_machine=1,center_ms=10),[8]*13+[6]*49)
    assert {row[0] for row in d}=={0,2,3,4}
    assert d[13][0]==3 and all(row[0]!=4 for row in d[13:23]) and d[23][0]==4
    long_loss=execute(replace(common,hold_ms=100,maximum_ms=120),[8]*14+[0]*65)
    assert long_loss[50][0]==0 and long_loss[50][1]&EXPIRED
    max_set=replace(common,start=IR,hold_ms=12,state_machine=1,release=JOINT,distance_mm=32,maximum_ms=54)
    e=execute(max_set,[8]*64)
    assert e[54][0]==0 and e[54][1]&EXPIRED
    encoder=replace(common,start=ENCODER,hold_ms=28,release=JOINT,distance_mm=24,state_machine=1)
    same_time=replace(encoder,start=APPLIED)
    uncal=execute(encoder,[1]*28+[6]*40)
    fallback=execute(same_time,[1]*28+[6]*40)
    assert any(r[1]&FALLBACK for r in uncal)
    assert [r[0:1]+r[2:5] for r in uncal]==[r[0:1]+r[2:5] for r in fallback]
    damaged=execute(encoder,[1]*45+[6]*30,True,197)
    assert any(r[5] for r in damaged[:13]) and not damaged[19][5]
    assert any(r[1]&FALLBACK for r in damaged[19:])
    return dict(immediate_strong_opposite="passed",weak_opposite_persistence_ms=9,
                center_contiguous_ms_before_exit=10,extended_loss_release="passed",max_hold_watchdog="passed",
                uncalibrated_vs_applied_timer="identical",front_counter_fault_fallback="passed")


def preserve(out):
    locations=("Src","Inc","Startup","tools","field43","track_model","results/sim38/firmware37",
               "simulator/vehicle.py","simulator/evaluate.py","simulator/experiment.py")
    subprocess.run(["git","diff","--exit-code",BASE,"--",*locations],cwd=ROOT,check=True)
    info=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    hashes={}
    for extension in ("hex","elf","map"):
        item=info[extension]
        actual=digest(ROOT/item["path"])
        assert actual==item["sha256"],item["path"]
        hashes[item["path"]]=actual
    inventory=json.loads((ROOT/"results/field43/firmware_inventory.json").read_text(encoding="utf-8"))
    for item in inventory:
        path=ROOT/item["path"]
        if item["image"] in ("37","SAFE05") and path.is_file():
            assert digest(path)==item["sha256"]
            hashes[item["path"]]=item["sha256"]
    baseline=ROOT/"tests/out/firmware37-host/verification.json"
    if baseline.is_file():
        replay=json.loads(baseline.read_text(encoding="utf-8"))
        assert replay["violations"]==0 and replay["minimum_off_ms"]==10
        json_out(out/"host_regression37.json",replay)
    return hashes


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=OUT)
    args=parser.parse_args()
    frozen=json.loads((args.out/"frozen.json").read_text(encoding="utf-8"))
    roster=[Policy(r["name"],r["family"],Setup(**r["setup"]),r["use_previous"]) for r in frozen["roster"]]
    all_libraries=libraries(WORK/"regression")
    checks=drive_test(all_libraries,roster)
    fixed=fixed_events(all_libraries)
    reports=[r for f in ("clock_grid","clock_compound","selective","encoder","state_machine","output_profiles",
                         "lap_development","independent") for r in read_csv(args.out/f"{f}.csv")]
    assert all(r["reversal_violations"]=="0" for r in reports)
    evidence=dict(base=BASE,**checks,fixed_cases=fixed,scored_runs=len(reports),
                  scored_channel_reversals=sum(int(r["reversal_count"]) for r in reports),
                  scored_reversal_violations=0,preserved_sha256=preserve(args.out))
    json_out(args.out/"host_verification.json",evidence)
    print(json.dumps({k:v for k,v in evidence.items() if k not in ("mode_coverage","preserved_sha256")},indent=2))


if __name__=="__main__":
    main()
