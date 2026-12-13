"""Generate portable, offline HTML reports beside CSV/JSON evidence."""

import csv
from dataclasses import asdict
from html import escape
import json
import math
from pathlib import Path
import re

from .model import BASE, COLS, evaluate, measured_geometry, replay, wheel_observations
from .motion import diagnostics, meter


def write_json(path, obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8",newline="\n")


def write_csv(path, rows):
    rows=list(rows)
    names=list(dict.fromkeys(k for row in rows for k in row))
    with path.open("w",encoding="utf-8-sig",newline="") as f:
        if names:
            writer=csv.DictWriter(f,names,lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


def key_for_directory(s):
    return re.sub(r"[^\w.-]","_",s).strip(". ")[:72] or "trial"


def section_links(names):
    return " · ".join(f'<a href="{escape(n)}">{escape(n)}</a>' for n in names)


def chart(name, series, x_max, markers=()):
    palette=("#235fa8","#a13337","#22755e","#72469c","#9a5c18","#50617a")
    y=[v for _,data in series for _,v in data if v is not None and math.isfinite(v)]
    if not y:
        return ""
    low,high=min(0,min(y)),max(0,max(y))
    high=max(low+1,high)

    def point(t,v):
        return 55+795*t/max(1,x_max),35+120*(high-v)/(high-low)

    lines=[]
    for (label,data),color in zip(series,palette):
        recent=None
        paths=[]
        for t,v in data:
            if v is None or not math.isfinite(v):
                recent=None
                continue
            x,yy=point(t,v)
            paths.append(f'{"M" if recent is None or t-recent>155 else "L"}{x:.2f},{yy:.2f}')
            recent=t
        lines.append(f'<path d="{" ".join(paths)}" stroke="{color}" stroke-width="1.7" fill="none"/>')
    marks=[]
    for t in sorted(set(markers)):
        x,_=point(t,0)
        marks.append(f'<path d="M{x:.2f},35 V155" stroke="#8c8d92" stroke-dasharray="3 3"/>')
    legend=" · ".join(f'<span style="color:{c}">{escape(label)}</span>' for (label,_),c in zip(series,palette))
    return (f'<figure><figcaption>{escape(name)}</figcaption><svg viewBox="0 0 870 180" role="img" aria-label="{escape(name)}">'
            f'<path d="M55,35 V155 H850" stroke="#8092a7" fill="none"/><text x="5" y="40">{high:.1f}</text>'
            f'<text x="5" y="157">{low:.1f}</text><text x="54" y="174">0</text><text x="786" y="174">{x_max/1000:.2f} s</text>'
            +"".join(marks+lines)+f'</svg><div>{legend}</div></figure>')


def table(headers,rows):
    def tag(values,t):
        return "<tr>"+"".join(f"<{t}>{escape(str(v) if v is not None else '—')}</{t}>" for v in values)+"</tr>"
    return "<table>"+tag(headers,"th")+"".join(tag(row,"td") for row in rows)+"</table>"


def trajectory(compared):
    rows=[(label,r) for label,points in compared.items() for r in points if r["observed_x_mm"] is not None and r["observed_y_mm"] is not None]
    if not rows:
        return ""
    sources=[("영상 차체 중심",[(r["observed_x_mm"],r["observed_y_mm"]) for r in next(iter(compared.values()))
                              if r["observed_x_mm"] is not None and r["observed_y_mm"] is not None],"#222d3d")]
    sources += [(key,[(r["predicted_x_mm"],r["predicted_y_mm"]) for label,r in rows if label==key],color)
                for key,color in (("baseline","#235fa8"),("candidate","#a13337")) if key in compared]
    xy=[point for _,ps,_ in sources for point in ps]
    x0,y0=min(x for x,y in xy),min(y for x,y in xy)
    scale=min(735/max(1,max(x for x,y in xy)-x0),290/max(1,max(y for x,y in xy)-y0))
    paths=[]
    for label,points,c in sources:
        coords=" ".join(f"{16+(x-x0)*scale:.2f},{16+(y-y0)*scale:.2f}" for x,y in points)
        paths.append(f'<polyline points="{coords}" stroke="{c}" stroke-width="2" fill="none"/>')
    legend=" · ".join(f'<span style="color:{c}">{escape(label)}</span>' for label,_,c in sources)
    return '<figure><figcaption>동일 영상 구간 바닥 궤적 (mm, 원점 정렬)</figcaption><svg viewBox="0 0 770 330" role="img" aria-label="바닥 궤적">'+"".join(paths)+f"</svg>{legend}</figure>"


def html(title, body):
    return ('<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width">'
            f'<title>{escape(title)}</title><style>body{{font:16px system-ui;max-width:1080px;margin:2rem auto;padding:0 1rem;'
            'line-height:1.55;color:#182c43;background:#f4f7f9}figure,table,section{background:#fff;padding:1rem;border:1px solid #d9e2ea}'
            'figure{margin:1rem 0}svg{width:100%;display:block}svg text{font-size:12px;fill:#45576b}table{border-collapse:collapse}'
            'td,th{padding:.4rem .7rem;border-bottom:1px solid #d9e2ea;text-align:left}a{color:#175ba8}</style>'
            f'<main><h1>{escape(title)}</h1>{body}</main></html>')


def analyze(trial,out,candidate=None):
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    log=trial.log
    w=trial.wheels
    events,shadow=diagnostics(log,w)
    if trial.meta.get("manual_segments"):
        events.extend(dict(ms=float(r["log_time_ms"]),event="manual_segment",segment=r["segment"]) for r in trial.meta["manual_segments"])
    summary=dict(trial_id=trial.name,mode=log.metadata.get("mode"),telemetry_stop=log.metadata.get("stop_reason"),
                 operator_race_result=trial.meta.get("race_result"),oled=trial.meta.get("oled"),regular=len(log.samples),
                 motion=len(log.motion),events=len(log.events),payload_sha256=log.digest,metadata=log.metadata,
                 issue_counts={k:sum(i["code"]==k for i in log.issues) for k in sorted({i["code"] for i in log.issues})},
                 same_time_conflicts=len(log.conflicts),geometry=measured_geometry(trial.meta),
                 synchronization=asdict(trial.sync) if trial.sync else None,homography_rmse_mm=trial.floor_fit_rmse_mm,
                 meter=meter(log,w),modeled={})
    write_csv(out/"encoder.csv",w)
    write_csv(out/"events.csv",[dict(r) for r in log.events])
    write_json(out/"integrity.json",dict(issues=log.issues,conflicts=log.conflicts))
    write_csv(out/"detected.csv",sorted(events,key=lambda r:r["ms"]))
    write_csv(out/"shadow.csv",shadow)
    write_csv(out/"poses.csv",trial.poses)
    names=["summary.json","encoder.csv","events.csv","detected.csv","shadow.csv","poses.csv","integrity.json"]
    compared={}
    if log.usable and log.motion[0]["ms"]<=10 and log.motion[-1]["ms"]<=32000:
        for label,settings in (("baseline",BASE),("candidate",candidate)):
            if settings is None:
                continue
            seq=replay(trial,settings)
            metrics,pose_comparison=evaluate(trial,seq,comparison=True)
            summary["modeled"][label]=metrics
            obs={b:(l,r) for a,b,l,r in wheel_observations(trial)}
            file=f"openloop_{label}.csv"
            write_csv(out/file,(dict(ms=int(r["ms"]),applied_left=r["applied_left"],applied_right=r["applied_right"],
                                      **dict(zip(COLS,seq[r["ms"]])),encoder_left_m_s=obs.get(r["ms"],(None,None))[0],
                                      encoder_right_m_s=obs.get(r["ms"],(None,None))[1]) for r in log.motion))
            names.append(file)
            if pose_comparison:
                compared[label]=pose_comparison
                file=f"floor_{label}.csv"
                write_csv(out/file,pose_comparison)
                names.append(file)
    write_json(out/"summary.json",summary)
    x_max=max((r["ms"] for r in log.samples+log.events),default=0)
    marks=[r["ms"] for r in log.events if r["stop_reason"] or r["finish_called"]]
    charts=[]
    for label,data,keys in (("IR 패턴·국소 상태·엔코더 개입",log.motion,("ir","stage","encoder_intervened")),
                            ("요청·적용 PWM",log.motion,("req_left","req_right","applied_left","applied_right")),
                            (f"바퀴 필터 속도 ({w[0]['unit']+'/s' if w else '—'})",w,
                             ("left_rear_filtered","right_rear_filtered","left_front_filtered","right_front_filtered","diff_filtered"))):
        charts.append(chart(label,[(k,[(r["ms"],r[k]) for r in data]) for k in keys],x_max,marks))
    if compared:
        for title,obs,pred in (("바닥 영상·모델 전진 속도 (m/s)","observed_interval_speed_m_s","predicted_forward_m_s"),
                               ("바닥 영상·모델 각속도 (rad/s)","observed_interval_yaw_rad_s","predicted_yaw_rad_s")):
            series=[("영상",[(r["log_time_ms"],r[obs]) for r in next(iter(compared.values()))])]
            series.extend((name,[(r["log_time_ms"],r[pred]) for r in rows]) for name,rows in compared.items())
            charts.append(chart(title,series,x_max,marks))
        charts.append(trajectory(compared))
    body=(f'<p>{section_links(names)}</p><p>정기 표본 {summary["regular"]}개 · 이벤트 {summary["events"]}개 · '
          f'같은 시각의 값 차이 {summary["same_time_conflicts"]}건</p>'
          '<p>실선은 10ms 표본을 연결한다. 점선은 기록된 결승 또는 정지 시각이다. 전기적 10ms 보호와 실제 완주는 이 로그에서 판정할 수 없다.</p>'
          '<p>Open-loop는 정기 applied PWM을 다음 기록까지 유지한다. 사이에 발생한 명령 변화 및 누락 구간은 복원되지 않는다. '
          '엔코더 속도는 바퀴 이동량 환산이며 모든 바퀴가 함께 미끄러지면 실제 차체 속도와 달라질 수 있다.</p>'
          +table(("항목","값"),((k,str(v)) for k,v in summary.items() if k not in ("metadata","modeled")))
          +"".join(charts)+"<h2>Open-loop 오차</h2>"
          +table(("설정","측정","값"),((label,k,round(v,5)) for label,metrics in summary["modeled"].items() for k,v in metrics.items()))
          +"<h2>관측 이벤트</h2>"+table(("ms","이벤트","내용"),((r["ms"],r["event"],str({k:v for k,v in r.items() if k not in ("ms","event")})) for r in events)))
    path=out/"report.html"
    path.write_text(html(f"43번 시험 {trial.name}",body),encoding="utf-8",newline="\n")
    return path


def batch_report(trials,out,result):
    meters=[]
    for t in trials:
        metrics=meter(t.log,t.wheels)
        if metrics:
            meters.append(dict(trial_id=t.name,session=t.meta.get("session_id"),battery_group=t.meta.get("battery_group"),**metrics))
    write_csv(out/"meters.csv",meters)
    variation=[]
    groups={(r["mode"],r["session"],r["battery_group"]) for r in meters}
    for mode,session,pack in sorted(groups,key=str):
        for k in ("forward_steady","diff_steady","rise_63pct_ms","coast_to_37pct_ms","coast_distance_observed"):
            for unit in ("mm/s","count/s"):
                values=[r[k] for r in meters if (r["mode"],r["session"],r["battery_group"])==(mode,session,pack)
                        and r.get("speed_unit")==unit and r.get(k) is not None and not r.get("aborted")]
                if values:
                    variation.append(dict(mode=mode,session=session,battery_group=pack,metric=k,unit=(unit if "steady" in k else unit.split("/")[0] if "distance" in k else "ms"),
                                          n=len(values),minimum=min(values),maximum=max(values),mean=sum(values)/len(values)))
    write_csv(out/"meter_repeats.csv",variation)
    rows=result.get("holdout_scores",[])
    write_csv(out/"holdout.csv",rows)
    report=html("43번 Open-loop 보정 검증",f'<p>{escape(result["status"])} · 입력 {escape(result["data_origin"])}</p>'
                +"<h2>독립 검증</h2>"+table(("구간","지표","표본 주행 수","기준","후보"),
                 ((r["category"],r["metric"],r["n"],round(r["baseline"],5),round(r["candidate"],5)) for r in rows))
                +"<h2>식별 범위</h2>"+table(("항목","조건"),result["interpretation"].items())
                +f'<p>{section_links(["fit.json","holdout.csv","meters.csv","meter_repeats.csv"])}</p>')
    (out/"report.html").write_text(report,encoding="utf-8",newline="\n")
