"""Compare independent corner changes in the archive-backed 1ms C loop."""

import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from functools import lru_cache
import json
import math
import os
from pathlib import Path
from statistics import median, pvariance

import numpy as np

from calibration36.geometry import Optics, read
from controller import ROOT
from controller35 import board35, build35
from controller38 import BASE, BASE_PROFILE, ENCODER_START, FIELDS, Controller38, build38, experiment
from encoder_model34 import WheelModel34
from evaluate import WRONG_MS
from experiment import run_trial
from experiment35 import Trial35, optics35
from report_sim import build_report
from simulate import aggregate, write_csv
from study38 import conditions, designs
from track import Track


BASELINES = ("U-TURN", "ENC-L", "BC300", "ADAPTIVE")
ENTRY, EXIT = 645, 845  # Original sensor centerline, first 90 degree corner only.
GATES = dict(median_entry_gain_px=1.0, p90_entry_regression_px=3.0,
             paired_time_gain_ms=120, additional_valid_laps=2, paired_recovery_tolerance_ms=20)


class Trial38(Trial35):
    def __init__(self, candidate, wheels, name):
        super().__init__(candidate, wheels, name)
        self.experimental = candidate.selection[0] == "38"
        if self.experimental:
            self.controller_class = Controller38
            if candidate.tuning[FIELDS.index("first")] == ENCODER_START:
                self.wheel = WheelModel34(wheels)
        self.flags = 0
        self.action_ms = [0] * 8
        self.car = None
        self.enter = self.exit = self.first_brake = None
        self.entry_speed = None
        self.firm = self.differential_at = self.yaw_at = None
        self.yaw_travel_px = None
        self.peak = 0.
        self.loss_at = self.last_wrong = None
        self.recovered = []
        self.wrong_events = 0

    def prepare(self, controller):
        if self.experimental:
            if self.wheel and self.wheel.cfg.calibrate:
                controller.calibrate(self.wheel.meter)
        else:
            super().prepare(controller)

    def step(self, controller, tick, raw):
        if not self.experimental:
            return super().step(controller,tick,raw)
        counts = self.wheel.counts if self.wheel else (0,0,0,0)
        self.last = controller.input(tick,raw,counts)
        self.flags = controller.entry_action() if not self.last.finish else 0
        return self.last

    def advance(self, car, tick):
        self.car = car
        super().advance(car,tick)

    def observe(self, ms, raw, sample, truth, mpp):
        if not self.experimental:
            super().observe(ms,raw,sample,truth,mpp)
        for bit in range(len(self.action_ms)):
            if self.flags & (1 << bit):
                self.action_ms[bit] += 4
        if self.first_brake is None and self.flags & 1:
            self.first_brake = ms
        if truth.wrong_at and ms-truth.wrong_at[0]>=WRONG_MS and truth.wrong_at[0]!=self.last_wrong:
            self.wrong_events += 1
            self.last_wrong = truth.wrong_at[0]
        if not raw and not sample.finish:
            if self.loss_at is None:
                self.loss_at = ms
        elif raw in (1,2,3,4,6,7,8,12,14) and self.loss_at is not None:
            if ms-self.loss_at>=12:
                self.recovered.append(ms-self.loss_at)
            self.loss_at = None
        if self.enter is None and truth.farthest>=ENTRY:
            self.enter = ms
            if self.car:
                self.entry_speed = (self.car.vl+self.car.vr)/2
        if self.exit is None and truth.farthest>=EXIT:
            self.exit = ms
        if self.car and self.exit is None and truth.farthest>=545:
            if self.firm is None and raw in (8,12):
                self.firm = (ms,self.car.y)
            if self.firm is not None:
                if self.differential_at is None and sample.right12-sample.left12>=120:
                    self.differential_at = ms
                if self.yaw_at is None and self.car.yaw<=-1.0:
                    self.yaw_at = ms
                    self.yaw_travel_px = max(0.,self.car.y-self.firm[1])
        if self.enter is not None and self.exit is None and ENTRY-45<=truth.projected<=EXIT+55:
            line = truth.track.line
            i = int(np.searchsorted(line.s,truth.projected,side="right"))-1
            f = (truth.projected-line.s[i])/line.ds[i]
            x = truth.anchor[0] - (line.x[i]+f*line.dx[i])
            y = truth.anchor[1] - (line.y[i]+f*line.dy[i])
            outward = (-line.dy[i]*x+line.dx[i]*y)/math.sqrt(line.d2[i])
            self.peak = max(self.peak, outward)

    def trace(self, sample):
        return {**super().trace(sample), "entry_flags38": self.flags,
                "local_state": sample.local_state, "local_action": sample.local_action}

    def metrics(self, end):
        censored = (end-self.loss_at if self.loss_at is not None and end-self.loss_at>=12 else 0)
        lengths = [*self.recovered, censored]
        return dict(entry_ms=self.enter, entry_speed_m_s=self.entry_speed,
                    first_corner_ms=self.exit-self.enter if self.exit is not None and self.enter is not None else None,
                    first_outside_px=round(self.peak,3) if self.enter is not None else None,
                    first_firm_left_ms=self.firm[0] if self.firm is not None else None,
                    first_firm_to_applied_diff_ms=self.differential_at-self.firm[0] if self.differential_at is not None else None,
                    first_firm_to_yaw_ms=self.yaw_at-self.firm[0] if self.yaw_at is not None else None,
                    first_firm_to_yaw_forward_px=self.yaw_travel_px,
                    recovery_events=len(self.recovered), unresolved_loss=int(censored>0),
                    recovery_total_ms=sum(lengths), recovery_peak_ms=max(lengths),
                    adjacent_events=self.wrong_events, entry_brake_start_ms=self.first_brake,
                    entry_brake_ms=self.action_ms[0], odometry_brake_ms=self.action_ms[1],
                    trend_brake_ms=self.action_ms[2], trend_turn_ms=self.action_ms[3],
                    trend_confirm_ms=self.action_ms[4], trend_settle_ms=self.action_ms[5],
                    recovery_override_ms=self.action_ms[6], launch_boost_ms=self.action_ms[7])


def initialize(libs):
    global LIBS, TRACK, NARROW
    LIBS = libs
    TRACK = Track(ROOT/"track_model")
    NARROW = Optics(read(ROOT/"results/sim36/geometry/upper_only.png", TRACK.size))


def trial(item):
    candidate, name, (vehicle,wheels,shape), split, detail = item
    model = Trial38(candidate,wheels,name)
    optics = {"upper25":NARROW,"original":TRACK.sensor}.get(shape)
    if optics is None:
        optics = optics35(TRACK,vehicle)
    summary, trace, speeds = run_trial(LIBS,candidate.label,name,vehicle,TRACK,candidate=candidate,
                                       encoder=model,optics_mask=optics,trace_ms=12 if detail else None)
    summary = {"split":split,"family":candidate.family,"optics":shape,
               **summary,**model.metrics(summary["end_ms"])}
    return summary,trace,speeds


def batch(pool, candidates, cases, split, detail=False, stage=None):
    work = [(c,k,v,split,detail) for c in candidates for k,v in cases.items()]
    print(f"{stage or split}: {len(work)} trials",flush=True)
    done = []
    for i,result in enumerate(pool.map(trial,work,chunksize=2),1):
        done.append(result)
        if i%60==0 or i==len(work):
            print(f"{stage or split}: {i}/{len(work)}",flush=True)
    return done


def score(rows):
    times = [r["lap_ms"] for r in rows if r["timed_success"]]
    def mid(key):
        values = [r[key] for r in rows if r[key] is not None]
        return round(median(values),3) if values else None
    return dict(mode=rows[0]["mode"], family=rows[0]["family"], runs=len(rows), timed=len(times),
                valid=sum(r["valid_lap"] for r in rows), sub8=sum(t<=8000 for t in times),
                median_ms=median(times) if times else None, variance_s2=pvariance(times)/1e6 if len(times)>1 else None,
                penalized_ms=round((sum(times)+(len(rows)-len(times))*32000)/len(rows),2),
                lower_pass=sum(r["lower_u_pass"] for r in rows), upper_pass=sum(r["upper_u_pass"] for r in rows),
                adjacent=sum(r["adjacent_events"] for r in rows), departures=sum(r["first_departure_ms"] is not None for r in rows),
                false_finish=sum(r["finish_class"] in ("early","off_stripe") for r in rows),
                violations=sum(r["reversal_violations"] for r in rows),
                entry_observed=sum(r["entry_ms"] is not None for r in rows),
                median_first_outside_px=mid("first_outside_px"), median_entry_m_s=mid("entry_speed_m_s"),
                median_first_corner_ms=mid("first_corner_ms"), median_recovery_ms=mid("recovery_total_ms"),
                median_firm_to_applied_diff_ms=mid("first_firm_to_applied_diff_ms"),
                median_firm_to_yaw_ms=mid("first_firm_to_yaw_ms"), median_firm_to_yaw_forward_px=mid("first_firm_to_yaw_forward_px"),
                first_brake_trials=sum(bool(r["entry_brake_ms"]) for r in rows),
                launch_boost_trials=sum(bool(r["launch_boost_ms"]) for r in rows),
                odometry_brake_trials=sum(bool(r["odometry_brake_ms"]) for r in rows))


def ranking(entry):
    return (entry["violations"], -entry["timed"], entry["false_finish"], entry["adjacent"],
            -entry["sub8"], entry["penalized_ms"], entry["median_first_outside_px"] or 0.)


def groups(runs):
    result = defaultdict(list)
    for row,_,_ in runs:
        result[row["mode"]].append(row)
    return result


def paired(rows, reference):
    there = {r["case"]:r for r in reference}
    shared = [(r,there[r["case"]]) for r in rows]
    entries = [(r["first_outside_px"], b["first_outside_px"]) for r,b in shared
               if r["first_outside_px"] is not None and b["first_outside_px"] is not None]
    times = [r["lap_ms"]-b["lap_ms"] for r,b in shared if r["timed_success"] and b["timed_success"]]
    peak = [a-b for a,b in entries]
    return dict(mode=rows[0]["mode"], shared_entry=len(peak),
                paired_median_outside_px=round(median(peak),3) if peak else None,
                paired_p90_outside_px=round(float(np.quantile(peak,.9)),3) if peak else None,
                common_finishes=len(times), median_paired_ms=median(times) if times else None,
                valid_gains=sum(r["timed_success"]>b["timed_success"] for r,b in shared),
                valid_losses=sum(r["timed_success"]<b["timed_success"] for r,b in shared),
                paired_median_recovery_ms=median(r["recovery_total_ms"]-b["recovery_total_ms"] for r,b in shared))


def decide(candidate, base, pair):
    if candidate["violations"]:
        return "reversal_protection"
    if any(candidate[k]>base[k] for k in ("false_finish","adjacent","departures")):
        return "finish_adjacent_or_departure_regressed"
    if any(candidate[k]<base[k] for k in ("valid","timed","sub8","lower_pass","upper_pass","entry_observed")):
        return "completion_or_sector_regressed"
    gain = pair["paired_median_outside_px"]
    if gain is None or gain> -GATES["median_entry_gain_px"] or pair["paired_p90_outside_px"]>GATES["p90_entry_regression_px"]:
        return "first_corner_gain_not_robust"
    lap = pair["median_paired_ms"]
    if (lap is None or lap> -GATES["paired_time_gain_ms"]) and pair["valid_gains"]-pair["valid_losses"]<GATES["additional_valid_laps"]:
        return "lap_gain_not_material"
    if pair["paired_median_recovery_ms"]>GATES["paired_recovery_tolerance_ms"]:
        return "recovery_regressed"
    return "qualified"


def config_dump(cases):
    return {name:dict(vehicle=asdict(v), encoder=asdict(e), optics=label) for name,(v,e,label) in cases.items()}


def dump(file, value):
    file.write_text(json.dumps(value,indent=2,ensure_ascii=False)+"\n",encoding="utf-8",newline="\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs",type=int,default=min(8,os.cpu_count() or 1))
    parser.add_argument("--output",type=Path,default=ROOT/"results/sim38")
    args = parser.parse_args()
    out = args.output.resolve()
    (out/"traces").mkdir(parents=True,exist_ok=True)
    develop, independent = conditions()
    work = ROOT/"tests/out/sim38"
    libraries = {**build35(work/"baseline",BASE), **build38(work/"experimental")}
    refs = [board35(n) for n in BASELINES]
    candidates = designs()
    parity = experiment("exact-profile","parity",BASE_PROFILE)
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libraries,)) as pool:
        train = batch(pool,[*refs,parity,*candidates],develop,"development")
        data = groups(train)
        reference = data["U-TURN"]
        keys = ("lap_ms","end_reason","reversal_count","finish_class","first_outside_px","recovery_total_ms")
        assert all(all(a[k]==b[k] for k in keys) for a,b in zip(reference,data[parity.label]))
        before = score(reference)
        ranks = {c.label:score(data[c.label]) for c in candidates}
        # A family leader is evaluated even when no integration candidate is
        # justified. Combine only individually non-regressing development runs.
        passing = [c for c in candidates if decide(ranks[c.label],before,paired(data[c.label],reference))=="qualified"]
        choose = lambda values:min(values,key=lambda c:ranking(ranks[c.label]))
        leaders = [next(c for c in candidates if c.label=="launch-only"),
                   choose([c for c in candidates if c.label.startswith("time-")]),
                   choose([c for c in candidates if c.label.startswith("odometry-")]),
                   *[choose([c for c in candidates if c.family==family]) for family in ("B","C")]]
        if len({c.family for c in passing})>1:
            combination = BASE_PROFILE.copy()
            for family in ("A","B","C"):
                good = [c for c in passing if c.family==family]
                if good:
                    combination.update({k:v for k,v in zip(FIELDS,choose(good).tuning) if BASE_PROFILE[k]!=v})
            combo = experiment("combined","AB-C",combination)
            combo_runs = batch(pool,[combo],develop,"development",stage="development_combination")
            train.extend(combo_runs)
            ranks[combo.label] = score(groups(combo_runs)[combo.label])
            leaders.append(combo)
        ready = list({mode.label:mode for mode in [*leaders,*sorted(passing,key=lambda c:ranking(ranks[c.label]))[:2]]}.values())
        settings = {c.label:dict(zip(FIELDS,c.tuning)) for c in [*candidates,*ready]}
        dump(out/"frozen.json",dict(base=BASE,selection_completed_before_holdout=True,gates=GATES,
                 models=settings,holdout_candidates=[c.label for c in ready],development=config_dump(develop),
                 independent=config_dump(independent),first_curve_map_px=[ENTRY,EXIT]))
        holdout = batch(pool,[*refs,*ready],independent,"holdout")
        hold = groups(holdout)
        old = score(hold["U-TURN"])
        score_rows = [score(rows) for rows in hold.values()]
        compare = {r["mode"]:r for r in score_rows}
        decisions = []
        for mode in ready:
            pair = paired(hold[mode.label],hold["U-TURN"])
            choice = decide(compare[mode.label],old,pair)
            decisions.append(dict(**pair,decision=choice))
        qualified = [r["mode"] for r in decisions if r["decision"]=="qualified"]
        diagnostic = min(ready,key=lambda c:ranking(compare[c.label]))
        prior_brake = [m for m in ready if m.label.startswith(("time-","odometry-"))]
        time_mode = next(m for m in prior_brake if m.label.startswith("time-"))
        shortlist = hold[time_mode.label]
        success = next((r["case"] for r in shortlist if r["timed_success"]),None)
        failure = next((r["case"] for r in shortlist if not r["timed_success"]),None)
        if failure is None:
            failure = next((r["case"] for r in hold["U-TURN"] if not r["timed_success"]),None)
        names = tuple(dict.fromkeys(k for k in (success,failure,"reserve_near") if k is not None))
        represented = list({m.label:m for m in (refs[0],*prior_brake,diagnostic)}.values())
        representative = batch(pool,represented,{k:independent[k] for k in names},"holdout",True,"trace")

    write_csv(out/"development.csv",[r for r,_,_ in train])
    write_csv(out/"development_scores.csv",[score(v) for v in groups(train).values()])
    write_csv(out/"holdout.csv",[r for r,_,_ in holdout])
    write_csv(out/"holdout_scores.csv",score_rows)
    write_csv(out/"paired_decisions.csv",decisions)
    write_csv(out/"paired_launch_control.csv",[paired(hold[c.label],hold["launch-only"]) for c in ready
              if c.label.startswith(("time-","odometry-"))])
    dump(out/"decision.json",dict(qualified=qualified,baseline="U-TURN",qualification=decisions,
         representative=diagnostic.label,independent_cases=len(independent)))
    series=[]
    for row,trace,speeds in representative:
        rel = f'traces/{row["mode"]}--{row["case"]}.csv'
        write_csv(out/rel,trace)
        series.append((row,trace,speeds,rel))
    track = Track(ROOT/"track_model")
    summaries = [r for r,_,_ in holdout]
    aggregate_rows,failures = aggregate(summaries,hold)
    write_csv(out/"aggregate.csv",aggregate_rows)
    if failures:
        write_csv(out/"failures.csv",failures)
    write_csv(out/"segment_speeds.csv",[row for _,_,speeds in holdout for row in speeds])
    build_report(out,ROOT/"track_model",track,series,aggregate_rows,summaries)
    file = out/"report.html"
    html = file.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","38번 코너 진입 비교")
    html = html.replace('href="summary.csv"','href="holdout.csv"')
    html = html.replace('href="manifest.json"','href="frozen.json"')
    html = html.replace('id="traceLink" href="holdout.csv"',f'id="traceLink" href="{series[0][3]}"')
    if not failures:
        html = html.replace(' · <a href="failures.csv">실패 분포</a>',"")
    html = html.replace('<section id="replay">','<p><a href="holdout_scores.csv">독립 요약</a> · '
                       '<a href="paired_decisions.csv">동일 조건의 오버슈트·랩타임 대조</a> · '
                       '<a href="frozen.json">고정 파라미터와 조건</a></p><section id="replay">')
    file.write_text(html,encoding="utf-8",newline="\n")
    print("Qualified:",qualified,flush=True)


if __name__=="__main__":
    main()
