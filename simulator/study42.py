"""Live-input experiment designs, development selection and a frozen holdout."""

from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from itertools import combinations
import json

from compare41 import paired
from compare42 import BASE, BASELINES, ORACLE, WORK, batch, group, initialize, save, score42
from controller import ROOT
from controller41 import BASE41
from controller42 import DEFAULT, FIELDS, build42, params42
from encoder_model34 import EncoderConfig34
from experiment import NOMINAL
from handoff41 import json_out, read_csv
from report_sim import build_report
from simulate import aggregate, write_csv
from study41 import datasets
from track import Track
from trial42 import Design


def variant(name, family, **updates):
    return Design(f"{family}-{name}", family, tuning=params42(**updates))


def designs():
    hold = dict(hold_kind=2, hold_ms=60, hold_peak=110)
    return [
        variant("decay60", "B", **hold),
        variant("constant60", "B", **(hold | dict(hold_kind=1))),
        variant("edge60", "B", **(hold | dict(hold_kind=3))),
        variant("decay32", "B", **(hold | dict(hold_ms=32))),
        variant("decay100", "B", **(hold | dict(hold_ms=100))),
        variant("peak65", "B", **(hold | dict(hold_peak=65))),
        variant("peak160", "B", **(hold | dict(hold_peak=160))),
        variant("decay50pct", "B", **(hold | dict(decay_pct=50))),
        variant("P8", "C", method=1, kp=8),
        variant("P13", "C", method=1, kp=13),
        variant("PD10", "C", method=2, kp=10, kd=4),
        variant("PD13-fast", "C", method=2, kp=13, kd=6),
        variant("PD-pin", "C", method=2, kp=15, kd=4, floor=0),
        variant("PD-strong-only-reverse", "C", method=2, kp=17, kd=5, floor=-210),
        variant("history", "C", method=3, kp=12, kd=4, floor=10),
        variant("raw-edge-hybrid", "C", method=4, kp=12, kd=4, floor=55),
        variant("rate", "D", encoder=1),
        variant("rate-trend", "D", encoder=2),
        variant("center-rate", "D", encoder=3, hold_ms=60, hold_peak=105),
        variant("center-distance", "D", encoder=4, hold_ms=76, hold_peak=125),
    ]


def conditions42():
    old_dev, old_check = datasets()
    development = {key: old_dev[key] for key in ("38-dev--nominal", "38-dev--fast_coast", "38-dev--narrow_upper", "38-dev--unmetered",
                                                "35-dev--develop_fresh_02", "35-dev--develop_inertia", "38-independent--reserve_slow_near")}
    development.update({key: old_check[key] for key in ("h01_coast", "h02_low_battery", "h03_close_yaw", "h06_stall", "h10_encoder_polarity")})
    car = replace(NOMINAL, max_ms=32000, map_m_per_px=.00075)
    wheels = EncoderConfig34(seed=4201)
    specs = (
        ("q01_inertia_inner", dict(top_speed_m_s=1.13, motor_rise_ms=45, motor_fall_ms=88, coast_ms=111, sensor_pitch_mm=13.8), {}, "upper25"),
        ("q02_pack_weak", dict(size_factor=1.06, top_speed_m_s=.71, motor_rise_ms=116, pwm_deadband=74, motor_bias=.032),
         dict(counts_per_revolution=252, meter_error=(.052,.017,.038,-.021)), "tape"),
        ("q03_soft_right", dict(wheel_track_m=.119, turn_efficiency=.609, yaw_tau_ms=47, skid_loss=.285, start_heading_error_deg=3.7),
         dict(wheel_slip=.26, missed_probability=.022), "upper25"),
        ("q04_fast_tight", dict(size_factor=.91, top_speed_m_s=1.085, turn_efficiency=.866, sensor_fore_mm=43.5, start_offset_mm=-5.2),
         dict(counts_per_revolution=458, wheel_diameter_mm=58), "original"),
        ("q05_near_late", dict(top_speed_m_s=.924, sensor_fore_mm=58.5, yaw_tau_ms=41, motor_fall_ms=69, motor_bias=-.076),
         dict(noise_probability=.017, meter_error=(.019,-.035,.028,-.029)), "upper25"),
        ("q06_optics", dict(sensor_pitch_mm=17.7, sensor_coverage=.71, sensor_radius_mm=2.65, tape_width_mm=21, flip_probability=.0038, seed=426),
         dict(calibrate=False), "tape"),
        ("q07_stalled", dict(top_speed_m_s=.84, motor_fall_ms=67, coast_ms=88, start_heading_error_deg=-4.1, start_offset_mm=-3.4),
         dict(fault="stall_all", fault_from_ms=490, fault_to_ms=1290), "original"),
        ("q08_polarity", dict(size_factor=.967, sensor_fore_mm=51.2, sensor_pitch_mm=14.6, motor_bias=.054, start_heading_error_deg=5.1),
         dict(fault="reverse_right", fault_from_ms=820, fault_to_ms=2000), "upper25"),
        ("q09_rollover_skid", dict(turn_efficiency=.748, skid_loss=.30, top_speed_m_s=1.03, wheel_track_m=.11, motor_fall_ms=49),
         dict(starts=(2,65528,6,65521), wheel_slip=.31, counts_per_revolution=522, wheel_diameter_mm=59), "tape"),
        ("q10_long_front", dict(size_factor=1.11, motor_rise_ms=75, top_speed_m_s=.89, sensor_fore_mm=55, sensor_pitch_mm=15.6),
         dict(fault="stall_front", fault_from_ms=1400, fault_to_ms=1900), "original"),
        ("q11_bursts", dict(turn_efficiency=.83, yaw_tau_ms=19, coast_ms=51, motor_bias=-.045, start_offset_mm=3.65, flip_probability=.0029, seed=427),
         dict(fault="burst", fault_from_ms=1210, fault_to_ms=1800, missed_probability=.042), "upper25"),
        ("q12_late_brakes", dict(top_speed_m_s=.99, motor_fall_ms=93, coast_ms=99, sensor_fore_mm=50, tape_width_mm=27.1, sensor_coverage=.65),
         dict(calibrate=False, wheel_slip=.27), "tape"),
    )
    holdout = {label: (replace(car, **v), replace(wheels, seed=4203 + i, **w), shape) for i, (label, v, w, shape) in enumerate(specs)}
    assert {v for v, _, _ in holdout.values()}.isdisjoint(v for v, _, _ in (*old_dev.values(), *old_check.values()))
    return development, holdout


def configs(cases):
    return {k: dict(vehicle=asdict(v), encoder=asdict(e), optics=g) for k, (v, e, g) in cases.items()}


def rank(rows):
    s = score42(rows)
    return (s["violations"], -s["normal"], -s["valid"], s["false_finish"], s["adjacent"], -s["sub8"], s["penalized_ms"])


def selection_evidence(rows, base):
    s, b = score42(rows), score42(base)
    delta = paired(rows, base, b, s)
    common_gain = delta["paired_median_ms"]
    eligible = (s["normal"] >= b["normal"] and s["valid"] >= b["valid"] and
                s["false_finish"] <= b["false_finish"] and s["adjacent"] <= b["adjacent"] and
                (s["normal"] > b["normal"] or (common_gain is not None and common_gain <= -100)))
    return eligible


def combined(left, right):
    overrides = {k: v for option in (left, right) for k, v in zip(FIELDS, option.tuning) if DEFAULT[k] != v}
    # Center-based encoder modes and B have overlapping hold parameters.
    # Rate feedback can be combined with B without replacing its timer.
    if left.family == "B" and right.family == "D" and right.tuning[-1] >= 3:
        return None
    return Design(f"{left.name}+{right.name}", "combined", tuning=params42(**overrides))


def run_live(out, jobs, libraries, legacy):
    if not (out / "archive_closed_loop_parity.csv").is_file():
        raise RuntimeError("Complete --stage ablation before developing live variants")
    results_out = out
    setup, independent = conditions42()
    libraries = {**libraries, **legacy, **build42(WORK / "continuous")}
    options = designs()
    references = (*BASELINES, ORACLE)
    with ProcessPoolExecutor(max_workers=jobs, initializer=initialize, initargs=(libraries,)) as pool:
        dev = batch(pool, (*references, *options), setup, "development42")
        groups = group(dev)
        ref = groups["U-TURN"]
        leaders = [min((d for d in options if d.family == tag), key=lambda d: rank(groups[d.name])) for tag in "BCD"]
        eligible = [d for d in leaders if selection_evidence(groups[d.name], ref)]
        combinations_to_try = [m for left, right in combinations(eligible, 2) if (m := combined(left, right))]
        if combinations_to_try:
            dev += batch(pool, combinations_to_try, setup, "combination42")
            group_combined = group(dev)
            combinations_to_try = sorted(combinations_to_try, key=lambda d: rank(group_combined[d.name]))[:1]
        frozen = (*references, *leaders, *combinations_to_try)
        json_out(results_out / "frozen.json", dict(base=BASE, firmware_source=BASE41, development=configs(setup),
                 independent=configs(independent), designs=[asdict(x) for x in frozen], tuning_fields=FIELDS,
                 development_candidates=[asdict(x) for x in options], development_eligible=[d.name for d in eligible],
                 final_gate="41 gate plus valid laps cannot decrease", frozen_before_independent=True))
        hold = batch(pool, frozen, independent, "independent42")
        groups, scores = save(results_out, "independent", hold)
        new = [d for d in frozen if d.tuning]
        ref = groups["U-TURN"]
        decisions = []
        for d in new:
            gate = paired(groups[d.name], ref, scores["U-TURN"], scores[d.name])
            gate["valid_preserved"] = scores[d.name]["valid"] >= scores["U-TURN"]["valid"]
            gate["qualifies"] &= gate["valid_preserved"]
            decisions.append(gate)
        qualified = [g["mode"] for g in decisions if g["qualifies"]]
        best = min(new, key=lambda d: rank(groups[d.name]))
        cases = tuple(dict.fromkeys((next((r["case"] for r in groups[best.name] if r["timed_success"]), "q01_inertia_inner"),
                                     next((r["case"] for r in groups[best.name] if not r["timed_success"]), "q03_soft_right"),
                                     "q11_bursts")))
        chosen = list(dict.fromkeys((references[0], best, ORACLE, *[d for d in new if d.family == "D"])))
        examples = batch(pool, chosen, {k: independent[k] for k in cases}, "representative42", detail=True)
    save(results_out, "development", dev)
    write_csv(results_out / "decision.csv", decisions)
    json_out(results_out / "decision.json", dict(qualified=qualified, cases=cases, independent_runs=len(hold),
                                                 development_runs=len(dev), representative_runs=len(examples),
                                                 firmware_changed=False, conclusion="simulation only"))
    traces = results_out / "traces"
    traces.mkdir(exist_ok=True)
    episodes = []
    for row, trace, segments in examples:
        path = f'traces/{row["mode"]}--{row["case"]}.csv'
        write_csv(results_out / path, trace)
        speed = [dict(segment=r["segment"], mean_m_s=r["mean_forward_m_s"], max_m_s=r["max_forward_m_s"]) for r in segments]
        episodes.append((row, trace, speed, path))
    summaries = [r for r, _, _ in hold]
    summary, failures = aggregate(summaries, groups)
    write_csv(results_out / "aggregate.csv", summary)
    if failures:
        write_csv(results_out / "failure_locations.csv", failures)
    build_report(results_out, ROOT / "track_model", Track(ROOT / "track_model"), episodes, summary, summaries)
    html = results_out / "report.html"
    data = html.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교", "42번 연속 조향 비교")
    data = data.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    data = data.replace('href="segment_speeds.csv"','href="independent_segments.csv"')
    if failures:
        data = data.replace('href="failures.csv"','href="failure_locations.csv"')
    else:
        data = data.replace('href="failures.csv"','href="independent.csv"')
    data = data.replace('id="traceLink" href="independent.csv"', f'id="traceLink" href="{episodes[0][3]}"')
    data = data.replace('<section id="replay">', '<p><a href="README.md">실험 분석</a> · <a href="ablation_scores.csv">Oracle 제거 비교</a> · '
                        '<a href="independent_segments.csv">구간별 속도와 반전</a></p><section id="replay">')
    html.write_text(data, encoding="utf-8", newline="\n")
    print("Qualified", qualified, flush=True)


def fault_audit(out, jobs, libraries):
    """Diagnose the frozen D candidate without changing the independent decision."""
    _, independent = conditions42()
    frozen = json.loads((out / "frozen.json").read_text(encoding="utf-8"))
    assert json.dumps(frozen["independent"],sort_keys=True) == json.dumps(configs(independent),sort_keys=True)
    setting = next(d for d in frozen["designs"] if d["family"] == "D")
    tested = Design(setting["name"], "D", tuning=tuple(setting["tuning"]))
    base = BASELINES[0]
    original = {(r["mode"],r["case"]):r for r in read_csv(out / "independent.csv")}
    no_fault = {k:(v,replace(e,fault="none"),g) for k,(v,e,g) in independent.items() if e.fault!="none"}
    unmetered = {k:(v,replace(e,calibrate=False),g) for k,(v,e,g) in independent.items()}
    with ProcessPoolExecutor(max_workers=jobs, initializer=initialize, initargs=({**libraries, **build42(WORK/"audit")},)) as pool:
        runs = batch(pool,(tested,),no_fault,"injection_removed")
        runs += batch(pool,(tested,),unmetered,"calibration_disabled")
    fields = ("finish_ms","lap_ms","end_ms","timed_success","valid_lap","reversal_count","adjacent_events",
              "first_departure_ms","first_wrong_ms","corner_center_turn_ms","negative_applied_ms")

    def equal(value, before):
        return value == (float(before) if before else None)

    compare = []
    for r,_,_ in runs:
        reference = original[base.name,r["case"]]
        injected = original[tested.name,r["case"]]
        same = all(equal(r[k],reference[k]) for k in fields)
        if r["dataset"] == "calibration_disabled":
            assert same and r["encoder_assist_ms42"]==0
        compare.append(dict(dataset=r["dataset"],case=r["case"],original_injected=injected["enc_last_fault"],
                            u_turn_normal=reference["timed_success"],u_turn_ms=reference["finish_ms"],
                            independent_d_normal=injected["timed_success"],independent_d_ms=injected["finish_ms"],
                            diagnostic_d_normal=r["timed_success"],diagnostic_d_ms=r["finish_ms"],
                            assist_ms=r["encoder_assist_ms42"],fallback_ms=r["encoder_fallback_ms42"],
                            fault_samples=r["enc_fault_exposed_ticks"],same_as_u_turn_metrics=int(same),
                            violations=r["reversal_violations"]))
    write_csv(out / "encoder_fault_diagnostic.csv",compare)
