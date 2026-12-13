"""Encoder kinematics and field diagnostics based on regular samples only."""

from dataclasses import dataclass
from bisect import bisect_left
import math
from statistics import median

from .telemetry import METERS


TIMERS = ("tim2", "tim3", "tim4", "tim5")
MAPPING = ("left_rear", "right_rear", "left_front", "right_front")
DEFAULT_SIGNS = (1, -1, 1, -1)
IR_ERROR = (None,30,10,20,-10,None,0,14,-30,None,None,None,-20,None,-14,None)


def median_or_none(values):
    values = list(values)
    return median(values) if values else None


def delta16(new, old):
    return (new - old + 32768) % 65536 - 32768


@dataclass(frozen=True)
class Calibration:
    signs: tuple = DEFAULT_SIGNS
    mm_per_count: tuple | None = None

    @classmethod
    def from_trial(cls, trial):
        counts = trial.get("encoder_counts_1m")
        if counts is None:
            return cls()
        if len(counts) != 4 or any(not math.isfinite(n) or abs(n) < 120 or abs(n) > 60000 or int(n) != n for n in counts):
            raise ValueError("1m의 부호 있는 TIM2~5 카운트 4개가 필요합니다 (120–60000 counts/wheel)")
        magnitudes = [abs(n) for n in counts]
        total = sum(magnitudes)
        if any(abs(n * 4 - total) > total / 4 for n in magnitudes):
            raise ValueError("1m 계측 바퀴별 카운트 차이가 encoder34.h 보정 한도를 넘습니다")
        return cls(tuple(1 if n > 0 else -1 for n in counts), tuple(1000 / n for n in magnitudes))


def encoder(log, calibration):
    metric = calibration.mm_per_count is not None
    scales = calibration.mm_per_count or (1.,) * 4
    cumulative = [0.] * 4
    filtered = [None] * 4
    drive_at, moves, drive_sign = [None]*4, [None]*4, [0]*4
    previous = None
    outputs = []
    segment = 0
    for row in log.motion:
        t = row["ms"]
        pwms = [row["applied_" + side] for side in ("left", "right")]*2
        for i, pwm in enumerate(pwms):
            sign = ((pwm > 0) - (pwm < 0)) if abs(pwm) >= 155 else 0
            if sign != drive_sign[i] or drive_at[i] is None:
                drive_at[i], drive_sign[i] = t, sign
            if moves[i] is None:
                moves[i] = t
        flags, diff, v = [], [None]*4, [None]*4
        ac = None
        if previous is not None:
            dt = t - previous["ms"]
            diff = [delta16(row[k], previous[k]) * s for k, s in zip(TIMERS, calibration.signs)]
            distance = [d * scale for d, scale in zip(diff, scales)]
            jump = [i for i, d in enumerate(distance) if abs(diff[i])==32768 or abs(d)>(3*dt+4*scales[i] if metric else 1200)]
            if dt > 25 or jump:
                segment += 1
                cumulative, filtered = [0.]*4, [None]*4
                flags += ["gap"] if dt > 25 else []
                flags += ["jump_" + MAPPING[i] for i in jump]
            else:
                old_previous = filtered.copy()
                for i, d in enumerate(distance):
                    cumulative[i] += d
                    v[i] = d * 1000 / dt
                    if diff[i]:
                        moves[i] = t
                    if drive_sign[i] and t-drive_at[i] >= 112 and t-moves[i] >= 112:
                        flags.append("stall_" + MAPPING[i])
                    minimum = 1.8 if metric else 2
                    if t-drive_at[i] >= 64 and drive_sign[i]*d < -minimum:
                        flags.append("polarity_" + MAPPING[i])
                    # Equivalent to 1/3 innovation at the original 8ms sample point.
                    alpha = 1 - (2/3)**(dt/8)
                    filtered[i] = v[i] if filtered[i] is None else filtered[i] + alpha*(v[i]-filtered[i])
                for i, side in enumerate(("left", "right")):
                    a, b = distance[i], distance[i+2]
                    if abs(a-b) > (2.2 if metric else 3) + (abs(a)+abs(b))/4:
                        flags.append("pair_" + side)
                if None not in old_previous:
                    ac = (sum(filtered) - sum(old_previous)) / 4 * 1000/dt
        result = dict(ms=t, segment=segment, unit="mm" if metric else "count", flags="|".join(flags),
                      trusted=int(metric and None not in v and not flags))
        for i, k in enumerate(MAPPING):
            result.update({k+"_raw_count":row[TIMERS[i]], k+"_delta_count":diff[i], k+"_distance":cumulative[i],
                           k+"_speed":v[i], k+"_filtered":filtered[i]})
        for label, values in (("raw",v),("filtered",filtered)):
            left, right = ((values[0]+values[2])/2, (values[1]+values[3])/2) if None not in values else (None,None)
            result.update({f"left_{label}":left,f"right_{label}":right,
                           f"forward_{label}":(left+right)/2 if left is not None else None,
                           f"diff_{label}":left-right if left is not None else None})
        result["travel"] = sum(cumulative)/4
        result["diff_distance"] = (cumulative[0]+cumulative[2]-cumulative[1]-cumulative[3])/2
        result["acceleration"] = ac
        outputs.append(result)
        previous = row
    return outputs


def span(rows, predicate, minimum=30):
    start = previous = None
    for r in rows:
        t = r["ms"]
        if not predicate(r) or previous is not None and t-previous > 25:
            if start is not None and previous - start >= minimum:
                yield start, previous
            start = None
        if predicate(r) and start is None:
            start = t
        previous = t
    if start is not None and previous - start >= minimum:
        yield start, previous


def diagnostics(log, motion):
    findings = []
    shadow = []
    previous_error = previous_time = 0
    trend = None
    previous_sign = previous_change = 0
    signs = {"left": 0, "right": 0}
    times = [r["ms"] for r in motion]

    def mark(ms, event, **values):
        findings.append(dict(ms=ms, event=event, **values))

    for r, e in zip(log.motion, motion):
        t, raw = r["ms"], r["ir"]
        req, applied = (r[f"{prefix}_left"]-r[f"{prefix}_right"] for prefix in ("req","applied"))
        ir = IR_ERROR[raw]
        side = (ir > 0) - (ir < 0) if ir is not None else 0
        firm = raw in (1,3,8,12)
        if ir is None or trend is None or t-previous_time > 25 or ir*trend < 0:
            filtered, derivative = ir, 0
        else:
            filtered = (trend+ir)/2
            derivative = max(-12,min(12,(filtered-trend)*8/(t-previous_time)))
        trend, previous_time = filtered, t
        measured = e["diff_filtered"]
        opposite = bool(e["trusted"] and side and side*measured < -175)
        adjust = None
        proposed = None
        base_matches = bool(side and req*side>0 and log.metadata.get("mode")=="U-TURN")
        if firm and base_matches and e["trusted"] and not opposite:
            target = (420 if raw in (1,8) else 310)+max(-110,min(130,side*derivative*13))
            adjust = max(-70,min(65, round((target-side*measured)/5)))
            outer = max(r["req_left"],r["req_right"])
            inner = min(r["req_left"],r["req_right"])
            floor = (-399 if inner < -280 else -280) if inner < 0 else 0
            proposed = outer-max(22,min(outer-floor,abs(req)+adjust)) if outer>=22 else None
        shadow.append(dict(ms=t,ir=raw,firm=int(firm),error=ir,delta_error_per_8ms=derivative,
                           wheel_diff_mm_s=measured if e["unit"]=="mm" else None,encoder_sample_ok=e["trusted"],
                           front_rear_mismatch=int("pair_" in e["flags"]),opposite=int(opposite),base_request_left=r["req_left"],
                           base_request_right=r["req_right"],approx_adjust_pwm=adjust,approx_inner_pwm=proposed,
                           approx_req_left=proposed if side<0 else r["req_left"] if proposed is not None else None,
                           approx_req_right=proposed if side>0 else r["req_right"] if proposed is not None else None,
                           central_reacquire=int(raw==6 and previous_error not in (0,None) and r["stage"] in (1,2,3)),
                           evidence="10ms shadow, no hardware application"))
        for event, active in (("first_firm_ir",firm),("first_steer_request",abs(req)>=30),
                              ("first_steer_applied",abs(applied)>=30),("first_wheel_difference",e["trusted"] and abs(measured)>=70)):
            if active and all(r["event"] != event for r in findings):
                mark(t,event,ir=raw)
        if shadow[-1]["central_reacquire"]:
            mark(t,"corner_center_reacquire_inferred",stage=r["stage"])
        sign = (applied>0)-(applied<0) if abs(applied)>=30 else 0
        if sign and previous_sign and sign!=previous_sign:
            if previous_change and t-previous_change<=70:
                mark(t,"rapid_steering_sign_alternation",interval_ms=t-previous_change)
            previous_change = t
        if sign:
            previous_sign=sign
        for side_name in ("left", "right"):
            key="applied_"+side_name
            active_sign=(r[key]>0)-(r[key]<0)
            tracker=signs[side_name]
            if active_sign and tracker and active_sign!=tracker:
                k=side_name+"_filtered"
                pre,post=bisect_left(times,t-35),bisect_left(times,t+90)
                next_speed=motion[post][k] if post<len(times) and times[post]<=t+110 else None
                before_speed=motion[pre][k] if pre<len(times) and times[pre]<=t-15 else None
                crossing=next((q["ms"]-t for q in motion[bisect_left(times,t):bisect_left(times,t+250)]
                               if q[k] is not None and q[k]*active_sign>0),None)
                mark(t,"observed_pwm_reversal",wheel_side=side_name,pwm=r[key],speed_at_sample=e[side_name+"_filtered"],
                     speed_before_sample=before_speed,speed_near_100ms=next_speed,observed_new_speed_sign_ms=crossing,speed_unit=e["unit"]+"/s")
            if active_sign:
                signs[side_name]=active_sign
        if e["flags"]:
            mark(t,"encoder_quality",flags=e["flags"])
        previous_error = ir
    for name, predicate, duration in (("centered",lambda r:r["ir"]==6,100),("line_missing",lambda r:r["ir"]==0,30),
                                      ("negative_applied",lambda r:min(r["applied_left"],r["applied_right"])<0,10),
                                      ("steer_response_weak",lambda r:abs(r["req_left"]-r["req_right"])>=160 and
                                       r["trusted"] and (r["req_left"]-r["req_right"])*r["diff_filtered"] < 15000,40)):
        for start,end in span([r | e for r,e in zip(log.motion,motion)],predicate,duration):
            mark(start,name,end_ms=end)
    for r in log.events:
        if r["finish_called"]:
            mark(r["ms"],"finish_call")
        if r["stop_reason"]:
            mark(r["ms"],"stop_event",reason=r["stop_reason"])
    return sorted(findings,key=lambda r:r["ms"]),shadow


def meter(log, motion):
    mode = log.metadata.get("mode")
    if mode not in METERS:
        return None
    rows = [r | e for r,e in zip(log.motion,motion)]
    expected = METERS[mode]
    drive = [r for r in rows if r["stage"]==2 and (r["applied_left"],r["applied_right"])==expected]
    if not drive:
        return dict(mode=mode, issue="No expected applied PWM in stage 2")
    start, last = drive[0]["ms"],drive[-1]["ms"]
    coast = [r for r in rows if r["stage"]==3 and r["ms"]>last and not(r["applied_left"] or r["applied_right"])]
    filtered = [r for r in drive if r["trusted"] or (r["unit"]=="count" and not r["flags"])]
    tail = [r for r in filtered if r["ms"] >= start+(last-start)*.7 and r["forward_filtered"] is not None]
    metrics = dict(mode=mode, start_observed_ms=start, last_driven_sample_ms=last,
                   first_coast_sample_ms=coast[0]["ms"] if coast else None,
                   stage1_samples=sum(r["stage"]==1 for r in rows),stage2_samples=len(drive),stage3_samples=len(coast),
                   speed_unit=rows[0]["unit"]+"/s", aborted=(log.metadata.get("stop_reason")=="METER_ABORT"),
                   extra_stage2_applied=sum(r["stage"]==2 for r in rows)-len(drive),
                   tail_samples=len(tail), recording_period_ms=10)
    for key in (*MAPPING,"left","right","forward","diff"):
        metrics[key+"_steady"] = median_or_none(r[key+"_filtered"] for r in tail)
    v=metrics["forward_steady"]
    if v is not None and v>0:
        for label,fraction in (("start_delay_10pct",.10),("rise_63pct",.632),("rise_90pct",.90)):
            metrics[label+"_ms"] = next((r["ms"]-start for r in filtered if (r["forward_filtered"] or 0)>=v*fraction),None)
        if coast:
            stop=coast[0]["ms"]
            metrics["coast_to_37pct_ms"] = next((r["ms"]-stop for r in coast if r["forward_filtered"] is not None and r["forward_filtered"]<=v*.368),None)
            metrics["coast_to_10pct_ms"] = next((r["ms"]-stop for r in coast if r["forward_filtered"] is not None and r["forward_filtered"]<=v*.10),None)
            metrics["coast_distance_observed"] = coast[-1]["travel"]-coast[0]["travel"] if coast[-1]["segment"]==coast[0]["segment"] else None
    left,right=metrics["left_steady"],metrics["right_steady"]
    metrics["steady_left_right_fraction"]=(left-right)/(left+right) if left is not None and right is not None and left+right else None
    return metrics
