"""Replay the two 34 holdout failures with full-rate archived-C telemetry."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean

from controller import ROOT
from controller34 import board, build34
from controller35 import BASE35
from experiment import run_trial
from experiment35 import Trial35
from simulate import write_csv
from study34 import conditions34
from track import Track

CASES=("fresh_02","fresh_04")
MODES=("ABC","ENC","BC300")


def upper_metrics(summary,trace,track):
    origin=next(row for row in trace if row["progress_px"]>=2700)
    lead=next(row for row in trace if row["progress_px"]>=2500)
    finish=next((row for row in trace if row["progress_px"]>=3100),None)
    after=origin["ms"]
    before=finish["ms"] if finish else min(trace[-1]["ms"],after+850)
    rows=[r for r in trace if lead["ms"]<=r["ms"]<=before]
    u=[r for r in rows if r["ms"]>=after]
    first_zero=next((r for r in u if r["ir"]==0),None)
    reverse_req=next((r for r in u if r["req_right"]<0),None)
    reverse_applied=next((r for r in u if r["pwm_right"]<0),None)
    reaccel=[r for i,r in enumerate(rows[1:],1) if r["stable_cap"]>rows[i-1]["stable_cap"] and r["stable_cap"]>300]
    last_at_high=next((r for r in reversed(trace) if r["ms"]<after and r["stable_cap"]>300),None)
    changes=[]
    for r in rows:
        if not changes or changes[-1][1]!=r["ir"]:
            changes.append((int(r["ms"]-after),r["ir"]))
    tempo=rows[1]["ms"]-rows[0]["ms"]
    s=origin["progress_px"]
    line=track.line
    i=min(range(len(line.s)),key=lambda k:abs(line.s[k]-s))
    tangent=math.degrees(math.atan2(line.dy[i],line.dx[i]))
    steer=[(r["req_left"]>r["req_right"])-(r["req_left"]<r["req_right"]) for r in rows]
    nonzero=[a for a in steer if a]
    is_enc=summary["mode"]=="ENC"
    entry_gate=[r for r in rows if is_enc and r["phase"]==5 and r["enc_healthy"] and not r["enc_lost"] and
                r["enc_uncertainty_mm"]<=280 and r["ir"] not in (0,15) and r["req_left"]>=r["req_right"] and
                r["enc_velocity"]>60]
    zone_gate=[r for r in entry_gate if 72<=r["enc_distance_mm"]-r["odom_anchor_mm"]<386 and
               (r["enc_distance_mm"]-r["odom_anchor_mm"])+r["enc_velocity"]*265//1000>=216]
    return dict(mode=summary["mode"],case=summary["case"],timed_success=summary["timed_success"],
                farthest_px=summary["farthest_s_px"],failure_segment=summary["failure_segment"],
                upper_pass=summary["upper_u_pass"],entry_ms=after,entry_px=s,entry_speed_m_s=round(
                    (origin["v_left_m_s"]+origin["v_right_m_s"])/2,4),entry_heading_deg=origin["heading_deg"],
                entry_heading_error_deg=round((origin["heading_deg"]-tangent+180)%360-180,2),
                entry_left_m_s=origin["v_left_m_s"],entry_right_m_s=origin["v_right_m_s"],
                entry_req_left=origin["req_left"],entry_req_right=origin["req_right"],
                entry_pwm_left=origin["pwm_left"],entry_pwm_right=origin["pwm_right"],
                right_reverse_req_ms=reverse_req["ms"] if reverse_req else None,
                right_reverse_applied_ms=reverse_applied["ms"] if reverse_applied else None,
                first_no_line_ms=first_zero["ms"] if first_zero else None,
                first_no_line_x=first_zero["x_px"] if first_zero else None,first_no_line_y=first_zero["y_px"] if first_zero else None,
                first_no_line_progress_px=first_zero["progress_px"] if first_zero else None,
                missing_time_ms=tempo*sum(r["ir"]==0 for r in rows),return_probe_ms=tempo*sum(bool(r["return_probe_bits"]) for r in rows),
                wrong_line_ms=summary["first_wrong_ms"],first_departure_ms=summary["first_departure_ms"],
                direction_switches=sum(a!=b for a,b in zip(nonzero,nonzero[1:])),
                mean_approach_speed_m_s=round(mean((r["v_left_m_s"]+r["v_right_m_s"])/2 for r in rows if r["ms"]<after),4),
                history_at_entry=origin["history"],history_peak=max(r["history"] for r in rows),
                last_above_300_before_entry_ms=last_at_high["ms"] if last_at_high else None,
                last_above_300_before_entry_px=last_at_high["progress_px"] if last_at_high else None,
                reaccelerations_ms=" ".join(str(int(r["ms"])) for r in reaccel),
                entry_phase=origin["phase"],phase_set=" ".join(map(str,sorted({r["phase"] for r in rows}))),
                encoder_healthy_at_entry=origin.get("enc_healthy"),encoder_lost_at_entry=origin.get("enc_lost"),
                brake_steps_near_upper=summary.get("enc_upper_brake_steps"),
                upper_window_brake_steps=sum(bool(r["action"]&1) for r in rows) if is_enc else 0,
                enc_entry_gate_samples=len(entry_gate) if is_enc else None,
                enc_distance_gate_samples=len(zone_gate) if is_enc else None,
                enc_distance_gate_already_at_or_under_349=sum(max(r["req_left"],r["req_right"])<=349 for r in zone_gate) if is_enc else None,
                ir_changes=len(changes),first_ir_changes=" ".join(f"{t}:{raw:04b}" for t,raw in changes[:40]))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=ROOT/"results/sim35/baseline")
    args=parser.parse_args()
    out=args.output
    out.mkdir(parents=True,exist_ok=True)
    libs=build34(ROOT/"tests/out/sim35/analysis",BASE35,telemetry=True)
    track=Track(ROOT/"track_model")
    _,cases=conditions34()
    with (ROOT/"results/sim34/summary.csv").open(encoding="utf-8") as old:
        baseline={(r["mode"],r["case"]):r for r in csv.DictReader(old)}
    metrics=[]
    for case in CASES:
        vehicle,encoder=cases[case]
        for name in MODES:
            c=board(name)
            observed, trace,_=run_trial(libs,name,case,vehicle,track,candidate=c,trace_ms=1,encoder=Trial35(c,encoder,case))
            reference=baseline[name,case]
            for key in ("finish_class","timed_success","upper_u_pass","farthest_s_px","reversal_count"):
                assert str(observed[key])==reference[key],(name,case,key,observed[key],reference[key])
            if observed["farthest_s_px"]>=2700:
                metrics.append(upper_metrics(observed,trace,track))
            else:
                metrics.append(dict.fromkeys(metrics[0]) | {"mode":name,"case":case,
                               "timed_success":observed["timed_success"],"upper_pass":0,
                               "farthest_px":observed["farthest_s_px"],"failure_segment":observed["failure_segment"]})
            # Full 1ms input across the approach, corner and first reacquisition.
            start=next((r["ms"] for r in trace if r["progress_px"]>=2300),max(0,trace[-1]["ms"]-1500))
            passed=next((r["ms"] for r in trace if r["progress_px"]>=3200),trace[-1]["ms"])
            write_csv(out/f"{case}--{name}.csv",[r for r in trace if start<=r["ms"]<=passed])
    write_csv(out/"upper_metrics.csv",metrics)
    (out/"source.json").write_text(json.dumps({"source_commit":BASE35,"cases":CASES,"modes":MODES,"interval_ms":1},indent=2)+"\n",
                                  encoding="utf-8",newline="\n")
    print(f"{len(metrics)} archived trials agree with branch-34 summaries")


if __name__=="__main__":
    main()
