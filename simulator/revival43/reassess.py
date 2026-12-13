"""Apply measured-fit inputs to nearby model conditions and run a separate test split."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
import json
import math
from pathlib import Path
from random import Random

from handoff41 import json_out, read_csv
from simulate import write_csv

from .conditions import AXES, NOMINAL, SEEDS, Extra, compound, describe, restore as model_case, tune
from .controller import D_RATE, OUT, WORK, build, policies, retunes
from .study import digest, lap_batch, paired, rank, record
from .trials import initialize


FIT_RANGES=AXES|{"map_m_per_px":(.00060,.00106)}
FIT_FIELD=set(FIT_RANGES)


def fit_input(path,spread_path):
    data=json.loads(path.read_text(encoding="utf-8-sig"))
    candidate=data.get("candidate",data.get("parameters"))
    if not isinstance(candidate,dict): raise ValueError("The fit record has no physical candidate")
    labels=set(data.get("identified",[]))
    spread=json.loads(spread_path.read_text(encoding="utf-8-sig")) if spread_path else data.get("uncertainty",{})
    if not isinstance(spread,dict): raise ValueError("Uncertainty must map parameter names to nonnegative half-widths")
    for k,v in spread.items():
        if k not in FIT_FIELD or isinstance(v,bool) or not isinstance(v,(float,int)) or not 0<=v<10000:
            raise ValueError(f"Invalid uncertainty for {k}")
    labels.update(spread)
    if "turn_efficiency/wheel_track_m" in labels:
        width=float(candidate["wheel_track_m"])
        if width<=0: raise ValueError("Expected a positive width for the fitted yaw ratio")
        gain=float(candidate["turn_efficiency"])/width
        candidate=candidate|{"turn_efficiency":gain*(width if "wheel_track_m" in labels else NOMINAL.wheel_track_m)}
        labels.add("turn_efficiency")
    used={k:float(candidate[k]) for k in sorted(labels&FIT_FIELD&candidate.keys()) if candidate[k] is not None}
    if not used:
        raise ValueError("The fit has no identified parameter. Use the full 43 field fit.json with its identified list, or supply measured half-widths.")
    if not all(math.isfinite(v) for v in used.values()): raise ValueError("Expected finite fit parameters")
    defaults={k:(FIT_RANGES[k][1]-FIT_RANGES[k][0])*.21 for k in used if k in FIT_RANGES}
    widths=defaults|{k:v for k,v in spread.items() if k in used}
    car=replace(NOMINAL,**{k:v for k,v in used.items() if k in NOMINAL.__dataclass_fields__})
    car.validate()
    return car,used,widths,dict(data_origin=data.get("data_origin","unspecified"),status=data.get("status","unknown"),
                               accepted=bool(data.get("accepted",data.get("candidate_accepted",False))),
                               holdout_lap_evidence=bool(data.get("holdout_lap_evidence",False)),
                               missing_identification=sorted(FIT_FIELD-used.keys()),
                               outside_study_range=sorted(k for k,v in used.items() if not FIT_RANGES[k][0]<=v<=FIT_RANGES[k][1]),
                               provided_uncertainty=bool(spread),combined_yaw_gain="turn_efficiency/wheel_track_m" in labels)


def model_value(case,key):
    if key=="upper_gap_px": return 25 if case.geometry=="upper25" else 36
    if key=="encoder_scale_error": return sum(case.wheels.meter_error)/4
    if key=="encoder_front_error": return (sum(case.wheels.meter_error[2:])-sum(case.wheels.meter_error[:2]))/2
    if key in Extra.__dataclass_fields__: return getattr(case.extra,key)
    return getattr(case.car,key)


def field_cases(split,n,car,used,widths):
    cases=compound(split,n,car,widths)
    simple={"map_m_per_px","tape_width_mm","upper_gap_px","encoder_scale_error","encoder_front_error"}
    sampled=sorted(used.keys() & (simple|set(Extra.__dataclass_fields__)))
    rng=Random(SEEDS[split]+113)
    for key in sampled:
        lo,hi=FIT_RANGES[key]
        center=used[key]
        lower=0 if key in {"upper_gap_px","reverse_tau_ms","ir_delay_ms","ir_skew_ms","jitter_ms","encoder_delay_ms"} else min(lo,center)
        if center<lower or key in {"pwm_exponent","map_m_per_px","tape_width_mm","upper_gap_px"} and center<=0:
            raise ValueError(f"Invalid fitted {key}")
        offsets=list(range(n)); rng.shuffle(offsets)
        for i,cell in enumerate(offsets):
            sample=center+(2*(cell+rng.random())/n-1)*widths.get(key,0)
            value=max(lower,min(max(hi,center),sample))
            if key in ("ir_delay_ms","ir_skew_ms","jitter_ms","encoder_delay_ms"): value=int(round(value))
            geometry=cases[i].geometry
            if key=="encoder_scale_error" and "encoder_front_error" in used:
                diff=model_value(cases[i],"encoder_front_error")/2
                wheel=replace(cases[i].wheels,meter_error=(value-diff,value-diff,value+diff,value+diff))
                cases[i]=replace(cases[i],wheels=wheel)
            else:
                cases[i]=tune(cases[i],key,value)
            if key=="tape_width_mm" and geometry=="upper25": cases[i]=replace(cases[i],geometry=geometry)
    for case in cases: case.car.validate()
    return cases


def nearest(frozen,used,widths):
    rows=[]
    for item in (*frozen["control_cases"],*frozen["compound_dev"]):
        c=model_case(item)
        residual=[]
        for k,value in used.items():
            lo,hi=FIT_RANGES[k]
            width=widths.get(k,(hi-lo)*.28)
            x=model_value(c,k)
            residual.append(max(0,abs(x-value)-width)/max(.00001,hi-lo))
        rows.append(dict(case=c.name,distance=(sum(x*x for x in residual)/len(residual))**.5,axis=c.axis,level=c.level))
    return sorted(rows,key=lambda r:(r["distance"],r["case"]))[:10]


def hints(out,neighbors,frozen):
    near={r["case"]:1/(.075+r["distance"]) for r in neighbors}
    by={}
    archived=read_csv(out/"ofat.csv")+read_csv(out/"compound_dev.csv")
    for r in archived:
        if r["case"] in near: by.setdefault(r["mode"],{})[r["case"]]=r
    base=by[D_RATE.name]
    def cost(r): return float(r["finish_ms"]) if r["timed_success"]=="1" else 32000
    rows=[]
    for p in policies():
        if p.family=="reference" or p.name not in by: continue
        cases=base.keys()&by[p.name].keys()
        weighted=sum(near[k]*(cost(by[p.name][k])-cost(base[k])) for k in cases)/sum(near[k] for k in cases)
        observed=sum(by[p.name][k]["timed_success"]=="1" for k in cases)
        extra=sum((by[p.name][k]["first_wrong_ms"] or by[p.name][k]["finish_class"] in ("early","off_stripe")) and
                  not (base[k]["first_wrong_ms"] or base[k]["finish_class"] in ("early","off_stripe")) for k in cases)
        rows.append(dict(mode=p.name,family=p.family,neighbors=len(cases),normal=observed,weighted_penalty_delta_ms=round(weighted,4),
                         additional_path_or_finish_issues=extra))
    return sorted(rows,key=lambda r:(r["additional_path_or_finish_issues"],r["weighted_penalty_delta_ms"],-r["normal"],r["mode"]))


def reassess(pool,fit,out,source,uncertainty):
    car,used,widths,origin=fit_input(fit,uncertainty)
    frozen_path=source/"frozen.json"
    frozen=json.loads(frozen_path.read_text(encoding="utf-8"))
    neighbors=nearest(frozen,used,widths)
    ranking=hints(source,neighbors,frozen)
    models={p.name:p for p in policies()}
    first=models[ranking[0]["mode"]]
    other=next((models[r["mode"]] for r in ranking if r["family"]!=first.family),None)
    candidates=[first,*retunes(first),*([other] if other else [])]
    base=[models["U-TURN"],D_RATE]
    train=field_cases("field_train",6,car,used,widths)
    check=field_cases("field_check",9,car,used,widths)
    assert {c.car for c in train}.isdisjoint(c.car for c in check)
    _,scores=record(out,"local_fit",lap_batch(pool,[*base,*candidates],train,"calibrated_local_tuning"),False)
    best=min(candidates,key=lambda p:rank(scores[p.name]))
    json_out(out/"frozen_probe.json",dict(origin=origin,measurement_fields=used,half_widths=widths,
        fit_sha256=digest(fit),study_frozen_sha256=digest(frozen_path),nearest_development=neighbors,
        chosen=best.name,policies=[asdict(p) for p in (*base,*candidates)],compare=[p.name for p in base],
        tuning=[describe(c) for c in train],independent_model_cases=[describe(c) for c in check]))
    roster=list(dict.fromkeys([*base,first,best]))
    groups,stats=record(out,"independent",lap_batch(pool,roster,check,"calibrated_independent"),False)
    write_csv(out/"environment_neighbors.csv",neighbors)
    write_csv(out/"strategy_candidates.csv",ranking)
    check_delta=paired(groups[best.name],groups[D_RATE.name])
    candidate=stats[best.name]; baseline=stats[D_RATE.name]
    follow_up=(candidate["normal"]>=baseline["normal"] and check_delta["better"]>=2 and not check_delta["worse"] and
               all(candidate[k]<=baseline[k] for k in ("violations","adjacent","departures","false_finish")))
    json_out(out/"recommendation.json",dict(origin=origin,scope="hypothetical replay around the supplied fit; no field trial or firmware update",
             support="section 44 entry point; read only",policy=best.name,initial_candidate=first.name,
             before=[scores[p.name] for p in base],after=[stats[p.name] for p in roster],
             against_D_rate=check_delta,follow_up_in_model=follow_up,
             identified_fields=used,unknown_reverse_response="reverse_tau_ms" not in used,
             unknown_optics=not any(k.startswith("sensor_") for k in used)))


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument("--fit",type=Path,required=True)
    a.add_argument("--uncertainty",type=Path)
    a.add_argument("--source",type=Path,default=OUT)
    a.add_argument("--out",type=Path,required=True)
    a.add_argument("--jobs",type=int,default=8)
    args=a.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    libs=build(WORK/"field-probe")
    with ProcessPoolExecutor(max_workers=args.jobs,initializer=initialize,initargs=(libs,)) as pool:
        reassess(pool,args.fit,args.out,args.source,args.uncertainty)


if __name__=="__main__": main()
