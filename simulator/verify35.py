"""Verify the committed integration through the Mock HAL and the main loop."""

import argparse
import ctypes as ct
import json
from pathlib import Path

from controller import ROOT
from controller34 import MODES34, board, build34, simulate_meter
from controller35 import BASE35, FIELD_MENU35, MODES35, Controller35, board35, build35, tuned35
from course_cases import course_fixtures
from evaluate import ReversalAudit
from field_checks import FINISH_TIMES
from high_speed_cases import fixtures
from run import git
from simulate import write_csv
from study35 import DEFAULT35
from verify33 import PWM, OUTPUT, fields

START=(65525,6,65528,9)


def connect(libs,c):
    return Controller35(libs,c.label,selection=c.selection,tuning=c.tuning)


def legacy(libs,inputs):
    for mode in MODES34:
        for case,rows in inputs.items():
            if case.startswith("course_") or case in FINISH_TIMES:
                rules=range(3)
            else:
                rules=(0,)
            for rule in rules:
                with connect(libs,board35(mode,rule)) as new, connect(libs,board(mode,rule)) as old:
                    clocks=[simulate_meter(c,START,(1200,)*4) if mode=="ENC" else 0 for c in (new,old)]
                    audit=ReversalAudit()
                    for ms,(raw,*_) in enumerate(rows):
                        wheels=tuple((c+(ms//4)*(-1 if i&1 else 1))&65535 for i,c in enumerate(START))
                        a,b=[c.input(t+ms,raw,wheels) for c,t in zip((new,old),clocks)]
                        assert fields(a,OUTPUT)==fields(b,OUTPUT),(mode,case,rule,ms,fields(a,OUTPUT),fields(b,OUTPUT))
                        audit.remember(ms,fields(a,PWM))
                assert audit.violations==0
                yield dict(mode=mode,case=case,finish_rule=rule,samples=len(rows),different=0,
                           reversals=audit.count,minimum_off_ms=audit.minimum,violations=0)


def motion():
    samples=[]
    raw_counts=[float(c) for c in START]
    begin_fault=None
    for name,duration,raw,l,r in (
        ("straight",240,6,510,510),("blip",4,1,520,520),("approach",120,6,660,660),
        ("inner",33,2,780,180),("firm",55,3,900,-100),("edge",28,1,900,-100),
        ("short_center",8,6,895,30),("split",9,9,875,-60),("renewed_turn",55,3,790,-90),
        ("opposite",4,12,730,100),("center",225,6,510,510),
        ("fault_turn",190,3,870,-85),("finish",14,15,655,655),("stopped",60,6,0,0),
    ):
        for _ in range(duration):
            counts=tuple(int(c)&65535 for c in raw_counts)
            if name=="fault_turn" and begin_fault is None: begin_fault=counts[2]
            with_fault=(counts[0],counts[1],begin_fault,counts[3]) if begin_fault is not None else counts
            samples.append((name,raw,counts,with_fault))
            for i in range(4):
                raw_counts[i]+=(l if not i&1 else -r)/1000
    return samples


def new_modes(libs,frozen):
    examples=motion()
    experimental={**DEFAULT35,"features":7,"confirm_ms":0,"entry_ms":8,"exit_ms":45,"speed_mm_s":280}
    for name,case_a,case_b,do_calibrate,faulted,expect_equal in (
        ("frozen_vs_tuner_IR",board35("U-TURN"),tuned35("tuner",{**frozen,"features":frozen["features"]&3}),False,False,True),
        ("frozen_vs_tuner_encoder",board35("ENC-L"),tuned35("tuner encoder",frozen),True,False,True),
        ("uncalibrated_exact_IR",board35("ENC-L"),tuned35("tuner IR",{**frozen,"features":frozen["features"]&3}),False,True,True),
        ("fault_overlay",tuned35("rigged",experimental),tuned35("rigged IR",{**experimental,"features":3}),True,True,False),
    ):
        # Two controllers are needed simultaneously. The verifier builds a
        # second copy of the tunable library for the scripted fault case.
        if case_a.selection[0]==case_b.selection[0]:
            mode,profile,finish=case_b.selection[1:]
            case_b=type(case_b)(case_b.label,case_b.family,("35-twin",mode,profile,finish),case_b.tuning)
        with connect(libs,case_a) as a, connect(libs,case_b) as b:
            ta=simulate_meter(a,START,(1000,)*4) if do_calibrate else 0
            tb=simulate_meter(b,START,(1000,)*4) if do_calibrate and case_b.selection[1]==9 else 0
            metrics=ReversalAudit()
            saw_change=saw_fault=False
            phase_by_block={}
            for ms,(block,raw,normal,with_fault) in enumerate(examples):
                x,y=a.input(ta+ms,raw,with_fault if faulted else normal),b.input(tb+ms,raw,normal)
                metrics.remember(ms,fields(x,PWM))
                if expect_equal:
                    assert fields(x,OUTPUT)==fields(y,OUTPUT),(name,ms,raw,fields(x,OUTPUT),fields(y,OUTPUT))
                if x.local_action&8:
                    assert x.healthy and x.calibrated
                    saw_change=True
                if block=="fault_turn" and x.reason>1:
                    saw_fault=True
                    assert not x.local_action&8 and fields(x,OUTPUT[:2])==fields(y,OUTPUT[:2]),(name,ms,x.reason)
                if block=="opposite" and not x.finish:
                    assert x.req_left<=x.req_right,(name,ms,x.req_left,x.req_right)
                if block=="short_center" and name=="fault_overlay":
                    assert x.local_action&1,(name,ms,x.local_action)
                phase_by_block[block]=x.local_state
                yield dict(test=name,ms=ms,block=block,ir=raw,state=x.local_state,action=x.local_action,
                           req_l=x.req_left,req_r=x.req_right,pwm_l=x.left12,pwm_r=x.right12,finish=x.finish,
                           healthy=x.healthy,reason=x.reason,hold_ms=x.hold_ms,assist_ms=x.assist_ms)
            if name=="fault_overlay":
                assert phase_by_block["blip"]==0 and phase_by_block["edge"]==2 and phase_by_block["short_center"]==3,phase_by_block
                assert phase_by_block["opposite"]==0 and saw_change and saw_fault,(phase_by_block,saw_change,saw_fault)
            assert not metrics.violations


def safety(libs,commands,expected):
    for mode in MODES35:
        with connect(libs,board35(mode)) as ctrl:
            fn=ctrl.library.sim_test_drive
            fn.argtypes=(ct.c_uint32,ct.c_int,ct.c_int,ct.POINTER(ct.c_int))
            audit=ReversalAudit()
            output=(ct.c_int*5)()
            for ms,(l,r) in enumerate(commands):
                fn(ms,l,r,output)
                assert not output[4]
                if ms in expected:
                    a,b=expected[ms]
                    assert tuple(output[:4])==(a,a,b,b),(mode,ms,tuple(output[:4]),expected[ms])
                audit.remember(ms,output[:4])
        assert audit.minimum==10 and not audit.violations
        yield dict(mode=mode,reversals=audit.count,minimum_off_ms=audit.minimum,violations=0)


def finish_grid(libs,inputs):
    for mode in ("U-TURN","ENC-L"):
        for label,rows in inputs.items():
            for rule in range(3):
                first=None
                with connect(libs,board35(mode,rule)) as ctrl:
                    for tick,(raw,*_) in enumerate(rows):
                        s=ctrl.input(tick,raw,START)
                        if s.finish:
                            if first is None:
                                first=tick
                                assert raw==15 and s.diag_finish
                            assert s.finish==1 and fields(s,PWM)==(0,0,0,0)
                expected=FINISH_TIMES[label][rule] if rule<2 else None
                assert first==expected,(mode,label,rule,first,expected)
                yield dict(mode=mode,scenario=label,finish_rule=rule,first_ms=first,expected_ms=expected)


def panel(libs):
    with connect(libs,board35("BC300")) as ctrl:
        tick=0
        def hold(ms,buttons=0,running=False,raw=6):
            nonlocal tick
            for _ in range(ms):
                ctrl.input(tick,raw,START,keys=buttons,running=running)
                tick+=1
            return ctrl.sample
        def tap(keys,length=65):
            hold(length,keys)
            return hold(45)
        m=[MODES35.index(n) for n in (*FIELD_MENU35[1:],FIELD_MENU35[0])]
        s=hold(72)
        assert (s.selected,s.finish_rule)==(0,0)
        for selected in m:
            s=tap(1)
            assert s.selected==selected
            yield dict(check=f"menu {MODES35[selected]}",mode=s.selected,page=s.race_page,led=s.led)
        for page in (1,2,3,4,0):
            s=tap(2)
            assert s.race_page==page
            yield dict(check=f"page {page}",mode=s.selected,page=s.race_page,led=s.led)
        tap(1); tap(1); tap(1)
        s=hold(100,running=True,raw=1)
        assert s.run_mode==8 and s.local_entries>0
        s=hold(930,3,running=True,raw=6)
        entries=s.local_entries
        assert s.selected==8 and s.run_mode==8 and s.run_rule==0 and entries>0
        s=hold(10,running=True,raw=15)
        assert s.finish and s.diag_finish
        hold(60)
        for _ in range(4): s=tap(2)
        assert s.race_page==4 and s.led==28
        yield dict(check="post-run diagnostic header",mode=s.selected,page=s.race_page,led=s.led)
        s=hold(1,running=True)
        assert s.local_entries==s.hold_ms==s.assist_ms==0 and s.diag_finish==0
        yield dict(check="new run initializes control and diagnostics",mode=s.selected,page=s.race_page,led=s.led)
    with connect(libs,board35("ENC-L")) as ctrl:
        t=simulate_meter(ctrl,START,(1000,)*4)
        s=ctrl.input(t,6,START,running=False)
        assert s.calibrated and s.led==8
        yield dict(check="local encoder can capture calibration from panel",mode=s.selected,page=s.race_page,led=s.led)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit",help="archive the same firmware revision as the HEX")
    parser.add_argument("--output",type=Path,default=ROOT/"results/sim35")
    args=parser.parse_args()
    commit=git("rev-parse",f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out=args.output
    selected=json.loads((out/"frozen_selection.json").read_text(encoding="utf-8"))
    work=ROOT/"tests/out/sim35/verification"
    libs={**build34(work/"prior",BASE35,telemetry=True),**build35(work/"field",commit,tuner=True)}
    from shutil import copyfile
    twin=libs["35-tune"].with_stem("twin")
    copyfile(libs["35-tune"],twin)
    libs["35-twin"]=twin
    steering,direct,finishes,expected=fixtures()
    cases={**steering,**finishes,**{f"course_{k}":v.rows for k,v in course_fixtures().items()}}
    records={"legacy_parity":list(legacy(libs,cases)),"onboard_ir":list(new_modes(libs,selected["firmware_parameters"])),
             "direct_safety":list(safety(libs,direct["direct_safety"],expected)),"finish":list(finish_grid(libs,finishes)),
             "panel":list(panel(libs))}
    for name,rows in records.items(): write_csv(out/f"{name}.csv",rows)
    evidence={"source_commit":commit,"legacy_compared_samples":sum(r["samples"] for r in records["legacy_parity"]),
              **{name:len(rows) for name,rows in records.items()}}
    (out/"verification.json").write_text(json.dumps(evidence,indent=2)+"\n",encoding="utf-8",newline="\n")
    print(json.dumps(evidence,indent=2))


if __name__=="__main__":
    main()
