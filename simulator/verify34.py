"""Exercise the actual branch-34 C loop with frozen references and scripted wheels."""

import argparse
import ctypes as ct
import json
from pathlib import Path

from controller import Controller, ROOT
from controller32 import Candidate
from controller33 import build33, live
from controller34 import Controller34, MODES34, board, build34, prototype, simulate_meter
from course_cases import course_fixtures
from evaluate import ReversalAudit
from field_checks import FINISH_TIMES
from high_speed_cases import fixtures
from optimize34 import BASE34
from run import git
from simulate import write_csv
from study34 import DEFAULT34
from verify33 import PWM, OUTPUT, fields

START = (65532, 3, 65530, 5)


def open_mode(libs, candidate):
    kind=Controller34 if candidate.selection[0] in ("34","34-tune") else Controller
    return kind(libs,candidate.label,selection=candidate.selection,tuning=candidate.tuning)


def parity(libs, inputs, frozen):
    manifest=json.loads((ROOT/"results/sim33/manifest.json").read_text(encoding="utf-8"))
    refs={name:live(name) for name in (*MODES34[:5],"SAFE05")}
    for name in ("AC","ABC"):
        f=manifest["holds"][f"factor-{name}"]
        refs[name]=Candidate(f["label"],f["family"],tuple(f["selection"]),tuple(f["tuning"]))
    comparisons=[(board(name),ref) for name,ref in refs.items() if name!="SAFE05"]
    comparisons.extend((
        (board("ENC"),refs[MODES34[frozen["base"]]]),
        (prototype("ENC observer only",{**frozen,"features":0}),refs[MODES34[frozen["base"]]]),
        (prototype("BC399 observer only",{**frozen,"features":0,"base":1}),refs["BC399"]),
    ))
    for actual,expected in comparisons:
        for name,samples in inputs.items():
            audit=ReversalAudit()
            with open_mode(libs,actual) as new, open_mode(libs,expected) as old:
                calibration=simulate_meter(new,START,(1000,1000,1000,1000)) if "observer only" in actual.label else 0
                for ms,(raw,*_) in enumerate(samples):
                    counts=tuple((v+(ms//3)*(-1 if i&1 else 1))&65535 for i,v in enumerate(START))
                    a,b=new.input(ms+calibration,raw,counts),old.step(ms,raw)
                    assert fields(a,OUTPUT)==fields(b,OUTPUT), (actual.label,name,ms,raw,fields(a,OUTPUT),fields(b,OUTPUT))
                    audit.remember(ms,fields(a,PWM))
            assert not audit.violations
            yield dict(mode=actual.label,reference=expected.label,case=name,samples=len(samples),different=0,
                       reversals=audit.count,minimum_off_ms=audit.minimum,violations=0)


class Motion:
    def __init__(self, controller, case, *, meter=True):
        self.ctrl,self.case=controller,case
        self.mm=[0.]*4
        self.tick=simulate_meter(controller,START,(1000,)*4) if meter else 0
        self.t0=self.tick
        self.audit=ReversalAudit()
        self.rows=[]
        self.marks=[]

    def hold(self, count, raw, left, right, *, changes=None, keys=0, running=True):
        speeds=changes if changes is not None else (left,right,left,right)
        for _ in range(count):
            counters=tuple((v+int(x)*(-1 if i&1 else 1))&65535 for i,(v,x) in enumerate(zip(START,self.mm)))
            s=self.ctrl.input(self.tick,raw,counters,keys=keys,running=running)
            self.audit.remember(self.tick, fields(s,PWM))
            self.rows.append(dict(case=self.case,ms=self.tick-self.t0,ir=raw,cnt2=counters[0],cnt3=counters[1],
                                  cnt4=counters[2],cnt5=counters[3],left_pwm=s.left12,right_pwm=s.right12,
                                  healthy=s.healthy,reason=s.reason,last_fault=s.last_fault,phase=s.phase,stage=s.u_stage,
                                  lost=s.lost,action=s.action,meters_mm=s.distance_mm,turn_mm=s.turn_mm,
                                  position_mm=s.estimate_mm,relocks=s.recoveries))
            assert not (s.action and (not s.healthy or s.lost)), self.rows[-1]
            for i,speed in enumerate(speeds):
                self.mm[i]+=speed/1000
            self.tick+=1
        assert not self.audit.violations
        return self.ctrl.sample

    def mark(self, mark, **expected):
        s=self.ctrl.sample
        assert all(getattr(s,k)==v for k,v in expected.items()), (self.case,mark,expected,self.rows[-1])
        self.marks.append({**self.rows[-1],"check":mark})


def faults(libs):
    cases=("wrap_reverse", "front_mismatch", "stationary", "wrong_sign", "jump", "gap", "not_calibrated")
    for name in cases:
        with open_mode(libs,prototype(name,{**DEFAULT34,"features":7})) as ctrl:
            m=Motion(ctrl,name,meter=name!="not_calibrated")
            start=m.hold(240,6,500,500)
            if name=="not_calibrated":
                m.mark("no absolute actions without a successful meter capture",calibrated=0,lost=1,action=0)
                yield m
                continue
            assert start.healthy and abs(start.velocity-500)<45 and abs(start.distance_mm-116)<=3, m.rows[-1]
            if name=="wrap_reverse":
                # Check negative motion after observing both wrap directions.
                m.hold(60,8,-700,700)
                assert ctrl.sample.count0<120 and ctrl.sample.count1>120 and ctrl.sample.turn_mm< -45, m.rows[-1]
                m.mark("both wrap directions and negative displacement",healthy=1)
            elif name=="front_mismatch":
                m.hold(35,6,0,0,changes=(500,500,0,500))
                m.mark("front/rear disagree",reason=4,lost=2,action=0)
            elif name=="stationary":
                m.hold(160,6,0,0)
                m.mark("driven wheels stop reporting",reason=5,lost=2,action=0)
            elif name=="wrong_sign":
                m.hold(28,6,-500,-500)
                m.mark("both axle signs reversed while driving forwards",reason=6,lost=2,action=0)
            elif name=="jump":
                m.mm[2]+=4000
                m.hold(8,6,500,500)
                m.mark("unrealistic increment rejected",reason=3,lost=2,action=0)
            else:
                m.tick+=28
                m.hold(1,6,500,500)
                m.mark("missing sample interval rejected",reason=2,lost=2,action=0)
            if name not in ("wrap_reverse",):
                m.hold(54,6,500,500)
                m.mark("velocity recovers without inventing a course anchor",healthy=1,lost=2,action=0)
            yield m


def landmarks(libs):
    for features in (0, 1, 2, 4, 7):
        name=f"landmarks_features_{features}"
        with open_mode(libs,prototype(name,{**DEFAULT34,"features":features})) as ctrl:
            m=Motion(ctrl,name)
            m.hold(780,6,600,600)
            m.hold(25,3,600,600)
            m.mark("false right on first straight ignored",phase=0,action=0)
            m.hold(115,12,-130,700)
            m.mark("first left with wheel evidence",phase=1)
            m.hold(270,12,-170,730)
            m.hold(570,6,720,720)
            m.hold(340,3,850,-90)
            m.mark("lower U recognized",phase=2)
            m.hold(8,6,820,-20)
            m.mark("short center does not finish the U",phase=2,u_stage=3)
            m.hold(220,3,850,-90)
            m.hold(112,6,660,660)
            m.mark("true center and accumulated turn release lower U",phase=3)
            m.hold(460,6,650,650)
            m.mark("middle straight",phase=4)
            m.hold(100,12,-120,730)
            m.mark("upper left entry",phase=5)
            m.hold(285,6,650,650)
            m.hold(410,3,880,-95)
            m.mark("upper U recognized",phase=6)
            m.hold(2,4,880,-95)
            m.hold(8,9,880,-95)
            m.mark("ambiguous recovery depends on the separate flag",phase=6,action=4 if features&4 else 0)
            m.hold(160,3,880,-95)
            m.hold(8,6,780,-10)
            m.mark("upper center reacquired without premature release",phase=6,action=2 if features&2 else 0)
            m.hold(110,6,650,650)
            m.mark("upper U exit after sustained center and turn",phase=7,action=0)
            assert any(r["action"]&1 for r in m.rows)==bool(features&1)
            yield m

    with open_mode(libs,prototype("midcourse_relock",{**DEFAULT34,"features":7})) as ctrl:
        m=Motion(ctrl,"midcourse_relock")
        m.hold(200,6,600,600)
        m.hold(145,6,0,0)
        m.mark("fault drops the course",phase=9,lost=2)
        m.hold(2200,6,740,740)
        m.hold(95,12,-120,650)
        m.mark("one new landmark is insufficient",phase=9,recoveries=0)
        m.hold(198,6,680,680)
        m.hold(100,3,760,-100)
        m.mark("ordered left and right witnesses relock upper U",phase=6,recoveries=1,lost=0)
        m.hold(145,3,0,0)
        m.mark("new fault suppresses assistance again",phase=9,lost=2,action=0)
        yield m


def integration(libs, scripted, frozen):
    trace=next(m.rows for m in scripted if m.case=="landmarks_features_7")
    with open_mode(libs,board("ENC")) as actual, open_mode(libs,prototype("frozen optimizer",frozen)) as tuned:
        clocks=[simulate_meter(c,START,(1000,)*4) for c in (actual,tuned)]
        for row in trace:
            counts=tuple(row[f"cnt{i}"] for i in range(2,6))
            a,b=[c.input(base+row["ms"],row["ir"],counts) for c,base in zip((actual,tuned),clocks)]
            keys=(*OUTPUT,"phase","action","u_stage","reason","lost","estimate_mm","distance_mm")
            assert fields(a,keys)==fields(b,keys),row["ms"]
    with open_mode(libs,prototype("post-fault",{**DEFAULT34,"features":7})) as enc, open_mode(libs,board("BC399")) as ir:
        start=simulate_meter(enc,START,(1000,)*4)
        failed_at=None
        acted=False
        for row in trace:
            # Freeze front-left immediately after the first observed approach brake.
            counts=[row[f"cnt{i}"] for i in range(2,6)]
            if failed_at is not None:
                counts[2]=failed_at
            a,b=enc.input(start+row["ms"],row["ir"],counts),ir.input(row["ms"],row["ir"],counts)
            if failed_at is None and a.action&1:
                acted=True
                failed_at=counts[2]
            if a.lost==2:
                assert a.action==0 and fields(a,OUTPUT[:2])==fields(b,OUTPUT[:2]),row["ms"]
        assert acted and enc.sample.last_fault
    return len(trace)


def direct(libs, commands, expected):
    for name in MODES34:
        for case, rows in commands.items():
            with open_mode(libs,board(name)) as ctrl:
                fn=ctrl.library.sim_test_drive
                fn.argtypes=(ct.c_uint32,ct.c_int,ct.c_int,ct.POINTER(ct.c_int))
                audit=ReversalAudit()
                out=(ct.c_int*5)()
                for ms,(l,r) in enumerate(rows):
                    fn(ms,l,r,out)
                    assert not out[4]
                    audit.remember(ms,out[:4])
                    if case=="direct_safety" and ms in expected:
                        a,b=expected[ms]
                        assert tuple(out[:4])==(a,a,b,b)
            assert audit.minimum==10 and not audit.violations
            yield dict(mode=name,case=case,samples=len(rows),reversals=audit.count,minimum_off_ms=10,violations=0)


def finish(libs, cases):
    for mode in MODES34:
        for name, rows in cases.items():
            for rule in range(3):
                expected=FINISH_TIMES[name][rule] if rule<2 else None
                with open_mode(libs,board(mode,rule)) as ctrl:
                    first=None
                    for tick,(raw,*_) in enumerate(rows):
                        s=ctrl.input(tick,raw,START)
                        if s.finish:
                            if first is None:
                                first=tick
                                assert raw==15 and s.diag_finish
                            assert s.finish==1 and fields(s,PWM)==(0,0,0,0)
                assert first==expected,(mode,name,rule,first,expected)
                yield dict(mode=mode,case=name,rule=("22","28","COURSE")[rule],finish_ms=first,expected_ms=expected)


def panel(libs):
    colors=(8,20,12,16,24,28,4,16)
    with open_mode(libs,board("BC300")) as ctrl:
        t=0
        def hold(ms,keys=0,running=False):
            nonlocal t
            for _ in range(ms):
                ctrl.input(t,6,START,keys=keys,running=running)
                t+=1
            return ctrl.sample

        hold(70)
        for i in range(1,8):
            hold(65,1)
            s=hold(45)
            assert (s.selected,s.led)==(i,colors[i])
            yield dict(check=f"short KEY2 selects {MODES34[i]}",mode=s.selected,led=s.led,calibrated=s.calibrated)
        assert hold(385).led==0 and hold(162).led==16
        hold(890,1)
        s=hold(45)
        assert s.bench_active and not s.calibrated and s.led==28
        yield dict(check="long KEY2 opens idle bench",mode=s.selected,led=s.led,calibrated=s.calibrated)
        hold(890,1)
        s=hold(45)
        assert not s.bench_active and s.bench_rejected and not s.calibrated and s.led==4
        yield dict(check="zero-distance calibration rejected",mode=s.selected,led=s.led,calibrated=s.calibrated)
        hold(65,2); s=hold(45)
        assert s.page==1
        hold(890,2); s=hold(45)
        assert s.finish_rule==1 and s.page==0
        hold(890,1); assert hold(45).bench_active
        s=hold(920,1,True)
        assert not s.bench_active and s.run_mode==7 and s.run_rule==1 and s.selected==7
        hold(60,running=True)
        s=hold(100,2)
        assert s.finish_rule==1 and s.page==0
        yield dict(check="run cancels bench and locks settings",mode=s.selected,led=s.led,calibrated=s.calibrated)
    with open_mode(libs,board("ENC")) as ctrl:
        start=simulate_meter(ctrl,START,(1000,1000,1000,1000))
        s=ctrl.input(start,6,START,running=False)
        assert s.calibrated and s.led==8 and fields(s,("bench0","bench1","bench2","bench3"))==(1000,)*4
        yield dict(check="normalized 1m capture accepted",mode=s.selected,led=s.led,calibrated=s.calibrated)
    with open_mode(libs,board("ENC")) as ctrl:
        t=simulate_meter(ctrl,START,(1000,-1000,1000,1000))
        s=ctrl.input(t,6,START,running=False)
        assert not s.calibrated and s.bench_rejected and s.led==4
        yield dict(check="incorrect wheel sign prevents calibration",mode=s.selected,led=s.led,calibrated=s.calibrated)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit", help="use the same archived revision as the STM32 build")
    parser.add_argument("--output", type=Path, default=ROOT/"results/sim34")
    args=parser.parse_args()
    commit=git("rev-parse",f"{args.commit}^{{commit}}").decode().strip() if args.commit else None
    out=args.output
    frozen=json.loads((out/"frozen_encoder.json").read_text(encoding="utf-8"))["parameters"]
    work=ROOT/"tests/out/sim34/verification"
    libs={**build33(work/"base33",BASE34,tuner=True),**build34(work/"field",commit,tuner=True)}
    steering,commands,finishes,expected=fixtures()
    cases={**steering,**finishes,**{f"course_{n}":r.rows for n,r in course_fixtures().items()}}
    comparisons=list(parity(libs,cases,frozen))
    checks=list(faults(libs))+list(landmarks(libs))
    frozen_samples=integration(libs,checks,frozen)
    suite={"pwm_parity":comparisons,"direct_safety":list(direct(libs,commands,expected)),
           "finish":list(finish(libs,finishes)),"panel":list(panel(libs)),
           "encoder_checkpoints":[r for m in checks for r in m.marks],
           "onboard_script":[r for m in checks for r in m.rows]}
    for name,rows in suite.items():
        write_csv(out/f"{name}.csv",rows)
    evidence={"source_commit":commit, **{name:len(rows) for name,rows in suite.items()},
              "compared_pwm_samples":sum(r["samples"] for r in comparisons),
              "frozen_vs_tuner_samples":frozen_samples,"fallback_requested_pwm_match":True}
    (out/"verification.json").write_text(json.dumps(evidence,indent=2)+"\n",encoding="utf-8",newline="\n")
    print(json.dumps(evidence,indent=2))


if __name__=="__main__":
    main()
