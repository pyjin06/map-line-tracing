"""Frozen independent evaluation and deployability measurements."""

from dataclasses import asdict
from html import escape
import json

from controller import ROOT
from handoff41 import json_out
from report_sim import build_report
from simulate import aggregate, write_csv
from track import Track

from .models import load_runtime
from .quant import export_header, make_network
from .scenarios import generate
from .study import digest, evaluate, pair_rows, ranking, report_runs, summary
from .trial import Policy, REFERENCES


def graph(out,scores,families):
    names=list(dict.fromkeys([*REFERENCES,"Oracle40-fast","Oracle40-robust","Oracle40-no-speed-feedback",
              *[v[1] for v in families["bc_families"].values()],families["dagger_policies"][1],*families["quant_models"]]))
    names=[n for n in names if n in scores]
    h=140+32*len(names)
    entries=[f'<svg xmlns="http://www.w3.org/2000/svg" width="1020" height="{h}" viewBox="0 0 1020 {h}">',
             '<rect width="100%" height="100%" fill="#fff"/>',
             '<g font-family="Arial, sans-serif" font-size="14" fill="#1d343f">',
             '<text x="24" y="31" font-size="21">Independent simulation · 18 vehicle conditions</text>',
             '<text x="24" y="57">Blue = normal timing · Teal = sub-6 s normal timing · Orange = failed or invalid timing</text>']
    for i,name in enumerate(names):
        y=73+i*32
        s=scores[name]
        rem=s["cases"]-s["normal"]
        unit=540/s["cases"]
        normal=s["normal"]-s["sub6"]
        vals=((s["sub6"],"#128771"),(normal,"#346aa5"),(rem,"#e4b580"))
        entries.append(f'<text x="24" y="{y+15}">{escape(name)}</text>')
        x=358
        for value,color in vals:
            if value:
                entries.append(f'<rect x="{x:.2f}" y="{y}" width="{unit*value:.2f}" height="20" fill="{color}"/>')
                x+=unit*value
        entries.append(f'<text x="912" y="{y+15}">{s["normal"]}/{s["cases"]}</text>')
    entries.append('</g></svg>')
    (out/"steering_comparison.svg").write_text("\n".join(entries)+"\n",encoding="utf-8",newline="\n")


def decide(modes,groups_by_name,scores,freeze):
    reference=min(REFERENCES,key=lambda mode:ranking(scores[mode]))
    output=[]
    ref=scores[reference]
    rules=groups_by_name[reference]
    for p in modes:
        if not p.checkpoint:
            continue
        s=scores[p.name]
        pairing=pair_rows(groups_by_name[p.name],rules)
        no_regress=(all(s[k]<=ref[k] for k in ("violations","false_finishes","adjacent","departures")) and
                    all(s[k]>=ref[k] for k in ("normal","valid","sub8","upper_pass","lower_pass")))
        speed=pairing["paired_median_ms"]
        opportunity=(s["normal"]>ref["normal"] or (speed is not None and speed<=-100))
        output.append(pairing|dict(seed=p.seed,quant=p.quant,best_rule_reference=reference,no_regression=no_regress,
                                   qualified_simulation=no_regress and opportunity))
    verified={r["mode"] for r in output if r["qualified_simulation"]}
    families={**freeze["bc_families"],"DAgger":freeze["dagger_policies"]}
    eligible=[family for family,names in families.items() if len(set(names)&verified)>=2]
    return output,reference,eligible


def final_holdout(pool,out,work):
    path=out/"frozen.json"
    freeze=json.loads(path.read_text(encoding="utf-8"))
    assert freeze["scenario_manifest_sha256"]==digest(out/"scenarios.json")
    modes=[]
    for row in freeze["policies"]:
        data=dict(row)
        sha=data.pop("checkpoint_sha256",None)
        if data["checkpoint"]:
            p=out/data["checkpoint"]
            assert digest(p)==sha
            data["checkpoint"]=str(p)
        modes.append(Policy(**data))
    cases=generate("holdout")
    saved=json.loads((out/"scenarios.json").read_text(encoding="utf-8"))["splits"]["holdout"]
    assert json.dumps(saved,sort_keys=True)==json.dumps([asdict(c) for c in cases],sort_keys=True)
    assert set(c.name for c in cases)==set(freeze["holdout_names"])
    independent=evaluate(pool,modes,cases,"independent")
    chosen,scores=report_runs(out,"independent",independent,segments=True)
    decisions,reference,qualified=decide(modes,chosen,scores,freeze)
    write_csv(out/"independent_paired.csv",decisions)
    profile=[]
    for n,rows in chosen.items():
        for label,fault in (("fault_free",0),("fault_or_uncalibrated",1)):
            sample=[r for r in rows if r["case_has_fault"]==fault]
            if sample:
                profile.append(dict(condition=label,**summary(sample)))
    write_csv(out/"independent_fault_strata.csv",profile)
    by_seed=[]
    for role,names in {**freeze["bc_families"],"DAgger":freeze["dagger_policies"]}.items():
        for name in names:
            by_seed.append(dict(family=role,**scores[name]))
    write_csv(out/"seed_comparison.csv",by_seed)
    for compare_name,targets,refs in (
        ("dagger",freeze["dagger_policies"],freeze["matched_bc"]),
        ("map",freeze["bc_families"]["course_aware"],freeze["bc_families"]["course_matched_map_free"]),
        ("quantization",freeze["quant_models"],[freeze["quant_reference"]]*2),
    ):
        write_csv(out/f"{compare_name}_paired.csv",[pair_rows(chosen[n],chosen[m]) for n,m in zip(targets,refs)])
    focus=[next(p for p in modes if p.name==name) for name in ("U-TURN",reference,"Oracle40-fast",freeze["quant_reference"],
                       freeze["quant_models"][0],freeze["dagger_policies"][1])]
    focus=list(dict.fromkeys(focus))
    seen=chosen[freeze["quant_reference"]]
    example_names=list(dict.fromkeys((next((r["case"] for r in seen if r["timed_success"]),cases[0].name),
         next((r["case"] for r in seen if not r["timed_success"]),cases[1].name),
         next((r["case"] for r in chosen["Oracle40-fast"] if r["timed_success"]),cases[-1].name))))
    hold_cases={c.name:c for c in cases}
    episodes=evaluate(pool,focus,[hold_cases[k] for k in example_names],"representative",detail=True)
    (out/"traces").mkdir(exist_ok=True)
    items=[]
    for row,trace,speeds,_ in episodes:
        name=f"traces/{row['mode']}--{row['case']}.csv"
        write_csv(out/name,trace)
        items.append((row,trace,speeds,name))
    rows=[r for r,*_ in independent]
    summaries,failures=aggregate(rows,chosen)
    write_csv(out/"aggregate.csv",summaries)
    if failures: write_csv(out/"failures.csv",failures)
    write_csv(out/"segment_speeds.csv",[r for _,_,speeds,_ in independent for r in speeds])
    build_report(out,ROOT/"track_model",Track(ROOT/"track_model"),items,summaries,rows)
    report=out/"report.html"
    html=report.read_text(encoding="utf-8").replace("31번 폐쇄 루프 주행 비교","43번 AI 조향 독립 검증")
    html=html.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    html=html.replace('id="traceLink" href="independent.csv"',f'id="traceLink" href="{items[0][3]}"')
    html=html.replace('<section id="replay">','<p><a href="README.md">연구 결과</a> · <a href="steering_comparison.svg">정상 계측과 6초 미만 비교</a></p><section id="replay">')
    report.write_text(html,encoding="utf-8",newline="\n")
    graph(out,scores,freeze)
    model=next(p for p in modes if p.name==freeze["quant_reference"])
    runtime=load_runtime(model.checkpoint)
    for bits in (8,16):
        export_header(make_network(runtime,bits),out/"models"/f"example_int{bits}.h")
    json_out(out/"decision.json",dict(freeze_sha256=digest(path),best_rule_reference=reference,independent_cases=len(cases),
              independent_fault_cases=sum(c.fault for c in cases),runs=len(rows),replay_runs=len(episodes),
              qualified_simulation_families=qualified,physical_deployment=False,
              selection_gate="two of three seeds preserve valid/normal/<8s/turn passes, no new departure/adjacency/false finish, and improve common median>=100ms or normal count",
              quant_reference=freeze["quant_reference"]))
    print(f"Independent comparison: {len(cases)} cases, {len(rows)} runs, admitted software families {qualified}",flush=True)
