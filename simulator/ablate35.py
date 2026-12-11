"""Isolate ABC approach speed, reverse request timing, and each steering tier."""

import argparse
from pathlib import Path

from analyze35 import CASES, upper_metrics
from controller import ROOT
from controller34 import board, build34
from controller35 import BASE35, build35, tuned35
from experiment import run_trial
from experiment35 import Trial35
from simulate import write_csv
from study34 import conditions34
from study35 import DEFAULT35
from track import Track

ABC={**DEFAULT35,"high":399,"low":300,"inner":270,"stable_ms":55,"ramp_step":12,"ramp_ms":12,
     "penalty":25,"hold_ms":50,"middle":0,"edge":-399,"features":0,"confirm_ms":12}
INTERVENTIONS={
    "ABC-same-path": {},
    "ABC-cap300": {"high":300},
    "ABC-immediate": {"confirm_ms":0},
    "middle-weak": {"middle":-75},
    "middle-strong": {"middle":-150},
    "edge-zero": {"edge":0},
    "edge-weak": {"edge":-215},
    "corner-hold": {"features":1},
    "local-turn": {"features":2},
}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--commit")
    parser.add_argument("--output",type=Path,default=ROOT/"results/sim35/baseline")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    work=ROOT/"tests/out/sim35/ablation"
    libs={**build35(work/"new",args.commit,tuner=True),**build34(work/"baseline",BASE35,telemetry=True)}
    _,cases=conditions34()
    track=Track(ROOT/"track_model")
    results=[]
    for name in CASES:
        v,e=cases[name]
        c=board("ABC")
        abc,_,_=run_trial(libs,c.label,name,v,track,candidate=c,encoder=Trial35(c,e,name))
        for label,adjustment in INTERVENTIONS.items():
            c=tuned35(label,{**ABC,**adjustment})
            r,trace,_=run_trial(libs,label,name,v,track,candidate=c,trace_ms=1,encoder=Trial35(c,e,name))
            if not adjustment:
                for k in ("farthest_s_px","lap_ms","finish_class","reversal_count"):
                    assert r[k]==abc[k],(name,k,r[k],abc[k])
            data=upper_metrics(r,trace,track) if r["farthest_s_px"]>=2700 else {}
            columns=("entry_speed_m_s","entry_heading_error_deg","entry_ms","right_reverse_req_ms",
                     "right_reverse_applied_ms","first_no_line_ms","return_probe_ms","missing_time_ms")
            results.append(dict(case=name,variant=label,timed_success=r["timed_success"],upper_pass=r["upper_u_pass"],
                                lap_ms=r["lap_ms"],farthest_px=r["farthest_s_px"],wrong_line=r["wrong_line"],
                                failure_segment=r["failure_segment"],**{k:data.get(k) for k in columns}))
    write_csv(args.output/"one_factor_changes.csv",results)
    print(f"{len(results)} one-factor runs across the two development cases")


if __name__=="__main__":
    main()
