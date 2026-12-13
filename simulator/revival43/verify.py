"""Safety, archived output parity, and fixed-input digital PD diagnostics."""

import argparse
from dataclasses import replace
from pathlib import Path
import json
import math
import subprocess

from controller35 import MODES35
from controller42 import Controller42, build42, params42
from evaluate import ReversalAudit
from handoff41 import json_out, read_csv
from simulate import write_csv
from track import Track
from vehicle import Vehicle

from .conditions import Extra, NOMINAL
from .controller import BASE, D_RATE, OUT, ROOT, WORK, ControllerRevival, Policy, build, policies
from .plant import RevivalVehicle
from .study import digest
from .trials import IO_FIELDS, actual


def output(s): return tuple(getattr(s,k) for k in IO_FIELDS)


def counters(t):
    left=(7*t+3*min(t,320))//4
    right=(9*t+2*max(0,t-420))//4
    return tuple(n&65535 for n in (left-8,8-right,left-2,2-right))


def verify_common(libs):
    checks=0
    count=0
    min_off=1000
    restarts=0
    sequence=[15]*8+[6]*160+([8]*34+[4]*5+[6]*22+[3]*18+[1]*16+[0]*14+[9]*3+[6]*21)*8+[15]*26
    for name in ("BC300","BC399","TREND","U-TURN","ENC-L","ADAPTIVE","D-rate-trend"):
        p=D_RATE if name==D_RATE.name else Policy(name,board=name)
        for meter in (None,(2200,)*4):
            audit=ReversalAudit()
            with ControllerRevival(libs,p.name,selection=p.candidate.selection) as c, \
                 Controller42(libs,p.name,selection=("42",MODES35.index(p.board),0,0),tuning=p.steer42) as old:
                c.configure(p)
                if meter: c.calibrate(meter); old.calibrate(meter)
                for t,raw in enumerate(sequence):
                    left=c.input(t,raw,counters(t)); right=old.input(t,raw,counters(t))
                    assert output(left)==output(right),(name,t,output(left),output(right))
                    audit.remember(t,actual(left))
                    checks+=1
                assert left.finish==1 and not any(actual(left))
                for t in range(len(sequence),len(sequence)+28):
                    c.input(t,6,counters(t),running=False)
                assert not c.input(len(sequence)+29,6,counters(len(sequence)+29)).diag_finish
                restarts+=1
            assert audit.violations==0
            count+=audit.count
            if audit.minimum is not None: min_off=min(min_off,audit.minimum)
    audit=ReversalAudit()
    with ControllerRevival(libs,"override",selection=Policy("override").candidate.selection) as ctrl:
        ctrl.configure(Policy("override"))
        for t in range(390):
            left=399 if t%52<26 else -399
            ctrl.external(1,left,-left)
            a=ctrl.input(t,6 if t<370 else 15,counters(t))
            audit.remember(t,actual(a))
        assert a.finish==1 and not any(actual(a)) and not audit.violations and audit.count>=32 and audit.minimum==10
    return dict(archived_pwm_samples=checks,finish_and_restart_tests=restarts,baseline_reversals=count,
                requested_flip_reversals=audit.count,minimum_off_ms=min(audit.minimum,min_off),violations=0)


def plant_parity():
    track=Track(ROOT/"track_model")
    a=Vehicle(NOMINAL,track.start)
    b=RevivalVehicle(NOMINAL,track.start,Extra())
    for t in range(1024):
        p=(340,340) if t%270<130 else (-160,325) if t%270<205 else (0,0)
        ir_a=a.infrared(track.sensor,t)
        ir_b=b.infrared(track.sensor,t)
        assert ir_a==ir_b
        a.step(*p); b.step(*p)
        assert (a.x,a.y,a.h,a.vl,a.vr,a.yaw)==(b.x,b.y,b.h,b.vl,b.vr,b.yaw)
    slow=RevivalVehicle(NOMINAL,track.start,Extra(reverse_tau_ms=156))
    fast=RevivalVehicle(NOMINAL,track.start,Extra(reverse_tau_ms=37))
    for _ in range(130):
        slow.step(300,300); fast.step(300,300)
    for _ in range(10):
        slow.step(0,300); fast.step(0,300)
    for _ in range(48):
        slow.step(-399,300); fast.step(-399,300)
    assert fast.vl<slow.vl and abs(fast.yaw)>abs(slow.yaw)
    return dict(original_steps_exact=1024,slow_reverse_left_m_s=slow.vl,fast_reverse_left_m_s=fast.vl,
                interpretation="hypothetical mechanical response after the same ten ticks of zero applied PWM")


def verify_fallbacks(libs):
    encoders=("A-rate-center","B-wheel-diff","C-motion-brake","C-odometry-lead","C-brake-lead",
              "E-low-diff","E-inner-recover","F-course-odom","F-course-landmark","F-upper-home")
    count=0
    sequence=[15]*7+[6]*440+([4]*7+[12]*12+[8]*21+[6]*32+[0]*7+[9]*3+[14]*3+[6]*20)*4+[15]*24
    roster={p.name:p for p in policies()}
    for name in encoders:
        candidate=roster[name]
        base=replace(candidate,experiment=Policy("baseline").experiment)
        for calibrated in (False,True):
            with ControllerRevival(libs,name,selection=candidate.candidate.selection) as measured, \
                 ControllerRevival(libs,"fallback",selection=base.candidate.selection) as control:
                measured.configure(candidate); control.configure(base)
                if calibrated:
                    measured.calibrate((2200,)*4); control.calibrate((2200,)*4)
                for t,raw in enumerate(sequence):
                    invalid=(0,65000,34567,40000) if t//8%2 else (0,0,0,0)
                    a=measured.input(t,raw,invalid)
                    b=control.input(t,raw,invalid)
                    assert not a.encoder_trusted and output(a)==output(b),(name,calibrated,t)
                    count+=1
    return count


def quantify_pd(libs,out):
    chosen={p.name:p for p in policies()}
    roster=[chosen[name] for name in ("C-P8","C-PD10","C-PD-strong-only-reverse","A-time-normalized","A-filtered-slope","A-residual","U-TURN")]
    scenarios={
        "isolated_bit_noise": [6 if t not in (231,246,264,289,304,333,351,381,405,426,445,460) else (8 if t%2 else 1) for t in range(752)],
        "consistent_corner": [6]*230+[4]*19+[12]*24+[8]*52+[12]*20+[4]*18+[6]*90+[2]*18+[3]*35+[1]*54+[3]*17+[2]*7+[6]*168,
        "quantized_edge_toggle": [6]*230+[4,4,12,4,12,8,12,8]*23+[6]*289,
    }
    logs=[]; measures=[]
    for p in roster:
        for label,seq in scenarios.items():
            book=ReversalAudit()
            record=[]
            with ControllerRevival(libs,p.name,selection=p.candidate.selection) as c:
                c.configure(p)
                for tick,raw in enumerate(seq):
                    s=c.input(tick,raw,counters(tick))
                    book.remember(tick,actual(s))
                    record.append(dict(mode=p.name,fixture=label,ms=tick,ir=f"{raw:04b}",request_l=s.req_left,request_r=s.req_right,
                             apply_l=s.left12,apply_r=s.right12,delta_req=s.req_left-s.req_right,
                             delta_applied=s.left12-s.right12,digitized_slope=s.derivative))
                assert not book.violations
            active=record[210:]
            req=[r["delta_req"] for r in active]
            app=[r["delta_applied"] for r in active]
            vals=lambda a:sum(abs(y-x) for x,y in zip(a,a[1:]))
            area=sum(abs(x) for x in app)
            measures.append(dict(mode=p.name,fixture=label,peak_req_delta=max(map(abs,req)),peak_applied_delta=max(map(abs,app)),
                requested_total_variation=vals(req),applied_total_variation=vals(app),applied_absolute_delta_pwm_ms=area,
                saturated_reverse_ms=sum(min(r["request_l"],r["request_r"])<=-399 for r in active),
                guard_side_ms=sum(int(bool(r["request_l"] and not r["apply_l"]))+int(bool(r["request_r"] and not r["apply_r"])) for r in active),
                reversals=book.count,violations=book.violations))
            logs.extend(record[205:])
    write_csv(out/"pd_input_replay.csv",logs)
    write_csv(out/"pd_diagnostics.csv",measures)
    return len(logs)


def preservation(out):
    paths=("Src","Inc","Startup","tools","field43","track_model","results/field43","results/sim38/firmware37",
           "simulator/vehicle.py","simulator/experiment.py","simulator/evaluate.py")
    subprocess.run(["git","diff","--exit-code",BASE,"--",*paths],cwd=ROOT,check=True)
    old=json.loads((ROOT/"results/sim38/artifact_manifest.json").read_text(encoding="utf-8"))
    hashes={x["path"]:digest(ROOT/x["path"]) for x in (old["hex"],old["elf"],old["map"])}
    assert all(hashes[old[k]["path"]]==old[k]["sha256"] for k in ("hex","elf","map"))
    for path in ("tools","field43"):
        found=subprocess.check_output(["git","ls-tree","-r","--name-only",BASE,path],cwd=ROOT,text=True).splitlines()
        for name in found: hashes[name]=digest(ROOT/name)
    result=json.loads((ROOT/"tests/out/firmware37-host/verification.json").read_text(encoding="utf-8"))
    assert result["violations"]==0 and result["minimum_off_ms"]==10
    json_out(out/"host_regression37.json",result)
    return hashes


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=OUT)
    args=parser.parse_args()
    w=WORK/"verify"
    libs={**build(w),**build42(w/"archive42")}
    check=verify_common(libs)
    plant=plant_parity()
    fallback_samples=verify_fallbacks(libs)
    signals=quantify_pd(libs,args.out)
    data=[r for f in ("nominal","ofat","compound_dev","interactions","local_tuning","independent") for r in read_csv(args.out/f"{f}.csv")]
    new=[r for r in data if r["original"]=="0"]
    old=[r for r in data if r["original"]=="1"]
    assert all(r["reversal_violations"]=="0" for r in new)
    iso=read_csv(args.out/"corner_screen.csv")
    assert all(r["violations"]=="0" for r in iso)
    hashes=preservation(args.out)
    evidence=dict(base=BASE,**check,plant=plant,encoder_fallback_samples=fallback_samples,fixed_pd_samples=signals,common_lap_runs=len(new),
           common_lap_reversals=sum(int(r["reversal_count"]) for r in new),
           matched_corner_runs=len(iso),corner_reversals=sum(int(r["reversals"]) for r in iso),
           historical_runs=len(old),historical_reversal_violations=sum(int(r["reversal_violations"]) for r in old),
           board_hashes=hashes)
    json_out(args.out/"verification.json",evidence)
    print(json.dumps({k:v for k,v in evidence.items() if k!="board_hashes"},indent=2))


if __name__=="__main__": main()
