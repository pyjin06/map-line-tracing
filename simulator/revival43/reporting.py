"""Matched environment evidence and portable replay artifacts."""

from collections import defaultdict
from html import escape
import json
from pathlib import Path

from handoff41 import json_out, read_csv
from report_sim import build_report, table
from simulate import aggregate, write_csv
from track import Track

from .conditions import AXES, ofat, restore as restore_case
from .controller import BASE, BASE41, D_RATE, LEGACY_COMMITS, ROOT, SAFE35, TURN
from .study import MIN_GAIN, batch, compare, digest, group, lap_batch, paired, rank, record, score, supports
from .trials import CORNERS, TRACK_PATH, Fixture, isolated, lap


MEASURE={
 "top_speed_m_s":("배터리·PWM별 정속", "적용 PWM·4축 카운터·바닥 변위", "37 로그와 동기화된 눈금 영상", "10ms + 60fps 이상", "PWM 200·300·399 각 3회"),
 "pwm_deadband":("낮은 듀티에서의 출발 데드밴드", "회전 시작 PWM·바퀴 고정 마찰", "200 이상 고정 계측만으로는 범위 부족", "10ms + 바퀴 시작 표식", "실험실에서 지원하는 저출력 단계 3회"),
 "pwm_exponent":("정상 상태 PWM 곡선", "PWM별 바퀴와 바닥 속도", "37 고정 계측과 거리 표식", "10ms + 60fps 이상", "PWM 200·300·399 각 3회"),
 "motor_rise_ms":("시동 가속 시정수", "실제 적용 PWM 상승과 속도 응답", "37 카운터, 영상 바닥 변위", "10ms + 60fps 이상", "PWM 200·300·399 각 3회"),
 "motor_fall_ms":("전진 중 비영 PWM 감속", "PWM 하강 직전·후 속도", "37 주행의 적용 PWM 하강, 바닥 영상", "10ms + 100fps 권장", "같은 진입 속도 5회"),
 "coast_ms":("무출력 감쇠", "0 PWM 진입 이후 바닥·휠 정지 거리", "37 무출력 전환과 눈금 영상", "10ms + 60fps 이상", "PWM 300·399 각 3회"),
 "reverse_tau_ms":("실제 역회전 응답", "부호 요청·적용·무출력·바퀴 속도와 차체 회전", "37의 10ms 표본과 고속 영상. 고정 계측 5종은 역회전 미포함", "수 ms 응답에는 1ms 내외 별도 관측", "기존 주행 좌우 회전 각 5회"),
 "motor_bias":("좌우 속도 편차", "같은 적용 PWM의 좌우 카운터", "37 TIM2~5와 바닥 직진 눈금", "10ms 및 1m 거리", "각 직진 출력 3회"),
 "wheel_track_m":("유효 차폭", "휠 중심 폭과 차동 거리 대비 차체 yaw", "줄자와 바닥 기준 회전 영상", "정적 mm 및 100fps 권장", "좌우 회전 각 3회"),
 "turn_efficiency":("회전 효율", "차동 거리당 차체 각도", "37 카운터와 표식의 독립 yaw", "10ms + 100fps 권장", "두 속도에서 좌우 각 3회"),
 "yaw_tau_ms":("차체 yaw 응답 지연", "차동 속도 램프와 실제 회전 시작", "37 카운터 + 동기화된 방향 표식 영상", "100fps 이상, 짧은 지연은 수 ms 단위", "좌우 동일 코너 각 5회"),
 "skid_loss":("속도 의존 회전 미끄러짐", "바닥 yaw와 휠 차동, 진입 속도", "37 카운터 + 바닥 눈금 영상", "10ms + 100fps 권장", "서로 다른 두 속도에서 각 3회"),
 "longitudinal_turn_loss":("회전 중 전진 미끄러짐", "카운터 평균 이동량과 바닥 이동량", "바닥 보정 영상과 37 카운터", "10ms + 100fps 권장", "좌우 각 5회"),
 "sensor_fore_mm":("차축 기준 센서 앞거리", "차축 중심부터 네 센서의 중심선 거리", "정적 눈금, 센서 도달 시각 영상", "1mm 안팎", "다른 방법으로 2회"),
 "sensor_pitch_mm":("센서 간격", "네 수광부의 개별 좌표", "정적 눈금", "1mm 안팎", "좌우 교차 측정 2회"),
 "sensor_radius_mm":("광학 감지 반경", "테이프 경계와 IR 상태 변화", "천천히 통과한 영상과 37 IR", "1mm 안팎", "네 채널, 두 방향 각 3회"),
 "sensor_coverage":("테이프 경계 검출 임계", "검출 위치·조명·판정 반복성", "정적 테이프 간격 시험과 37 IR", "1mm 안팎", "조명 2조건, 채널별 각 3회"),
 "ir_delay_ms":("정면 테이프 통과 대비 IR 지연", "센서 위치의 경계 통과와 IR 비트 에지", "정합 영상 또는 별도 센서 타임스탬프", "1~2ms가 필요한 차이는 37 로그로 식별 곤란", "좌·우 경계 각 5회"),
 "ir_skew_ms":("채널별 검출 시점 차이", "동일 경계의 채널별 에지 시간", "37 IR은 10ms 구간 추세, 고속 센서 계측 별도", "1~2ms", "네 채널 각 5회"),
 "flip_probability":("IR 순간 오검출", "동일 자세 반복 중 내부 입력 분포", "37 로그와 고속 신호 관측", "1ms 근접 표본", "주행과 정지 각 5구간"),
 "jitter_ms":("제어 갱신 간격", "반전 무출력 구간과 출력 갱신 간격", "37 기본 로그, 짧은 간격은 로직 캡처 별도", "1ms 미만", "직선·코너 각 5구간"),
 "tape_width_mm":("테이프 폭", "지점별 검정 폭과 광택", "바닥 줄자와 영상", "1mm 안팎", "일반 구간과 U턴 각각 5점"),
 "size_factor":("지도 축척", "바닥의 독립적인 가로·세로 기준 거리", "실제 바닥 눈금, 원본 사진 좌표", "1mm와 1m 기준 거리", "두 축 각 2회"),
 "upper_gap_px":("상단 인접 테이프 간격", "두 테이프 가장자리와 센터 간격", "줄자·바닥 보정 영상", "1mm 안팎", "상단 U턴 구간 5점"),
 "encoder_scale_error":("네 바퀴 1m 스케일", "실제 1m 대비 TIM2~5 카운터", "37 보정 캡처 및 원시 카운터", "1m 기준과 10ms 로그", "각 방향 3회"),
 "encoder_delay_ms":("카운터·차동 속도 필터 지연", "타임스탬프와 바닥 기준 속도", "37 원시 카운터+독립 시간 앵커", "10ms 미만은 고속 참조", "직진 변경과 회전 시작 각 5회"),
 "encoder_front_error":("앞뒤 바퀴 차이", "직진·회전 때 앞뒤 누적 차분", "37 TIM2~5 및 바닥 흔적", "10ms + 60fps 이상", "1m 3회와 각 방향 회전 3회"),
}


def environment_map(out,roster,frozen):
    effects=[r for r in read_csv(out/"rank_reversals.csv") if r["reference"]=="D-rate-trend"]
    rows=[]
    for p in dict.fromkeys(roster):
        items=[r for r in effects if r["mode"]==p.name]
        if not items: continue
        gains=[r for r in items if r["changed_order"]=="1"]
        losses=[r for r in items if r["changed_order"]=="-1"]
        if p.family=="reference" and p.name==D_RATE.name: continue
        wins=sorted(gains,key=lambda a:float(a["penalty_delta_ms"]))
        bad=sorted(losses,key=lambda a:-float(a["penalty_delta_ms"]))
        local=next((r for r in frozen["rules"] if r["original"]==p.name),None)
        labels=lambda values:"|".join(r["case"] for r in values)
        rows.append(dict(mode=p.name,family=p.family,n=len(items),better=len(gains),worse=len(losses),
           favorable_conditions=labels(wins[:6]),unfavorable_conditions=labels(bad[:6]),
           associated_measurements="|".join(dict.fromkeys(MEASURE[r["axis"]][0] for r in (wins[:4]+bad[:3]))),
           verified_in="matched one-factor development runs",retuned_policy=local["policy"] if local else "",
           conditional_rule_supported=local["supported"] if local else 0))
    write_csv(out/"strategy_environment_map.csv",rows)
    priority=read_csv(out/"factor_priority.csv")
    plan=[]
    for i,r in enumerate(priority,1):
        name=r["axis"]
        quantity,signals,capture,resolution,repeats=MEASURE[name]
        impacted=dict.fromkeys(a["mode"] for a in effects if a["axis"]==name and
                               (a["reversal"]=="1" or a["opposite"]=="1"))
        plan.append(dict(priority=i,**r,quantity=quantity,signals=signals,capture=capture,
                         resolution=resolution,repeats=repeats,strategies="|".join(impacted)))
    write_csv(out/"measurement_priority.csv",plan)
    return rows


def heatmap(out):
    data=read_csv(out/"interactions.csv")
    results={(r["mode"],r["case"]):r for r in data}
    panels=(("B-zero-inside","reverse_tau_ms",(37,86,156),"sensor_fore_mm",(38,48,61)),
            ("D-hold-IR30","yaw_tau_ms",(12,25,58),"upper_gap_px",(25,36)))
    svg=['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 940 405" role="img">',
         '<title>정회전 및 회전 유지의 통제된 두 파라미터 민감도</title>',
         '<rect width="940" height="405" fill="white"/><g font-family="system-ui,sans-serif" fill="#203549">',
         '<text x="28" y="33" font-size="22">물리 조건에 따른 전략 순위</text>',
         '<text x="28" y="57" font-size="13">각 칸은 D-rate-trend와 같은 모델 조건의 비교 · 시뮬레이션</text>']
    cells=[]
    for k,(mode,ax,xx,ay,yy) in enumerate(panels):
        x0=56+460*k
        svg.append(f'<text x="{x0}" y="93" font-size="16">{mode}</text>')
        svg.append(f'<text x="{x0}" y="120" font-size="13">세로 {escape(ax)}</text>')
        for i,x in enumerate(xx):
            for j,y in enumerate(yy):
                name=f"{ax}{x}--{ay}{y}"
                candidate,base=results[(mode,name)],results[(D_RATE.name,name)]
                ok,good=(r["timed_success"]=="1" for r in (candidate,base))
                delta=float(candidate["finish_ms"])-float(base["finish_ms"]) if ok and good else None
                value=f"{delta:+.0f} ms" if delta is not None else "후보만 성공" if ok else "기준만 성공" if good else "둘 다 실패"
                palette="#caebe0" if ok and (not good or delta< -99) else "#f2d4ca" if good and (not ok or delta>99) else "#e5eaf0"
                px=x0+46+j*130; py=134+i*58
                svg+= [f'<rect width="115" height="46" x="{px}" y="{py}" rx="4" fill="{palette}"/>',
                       f'<text x="{px+57}" y="{py+28}" text-anchor="middle" font-size="13">{value}</text>']
                if j==0: svg.append(f'<text x="{x0+36}" y="{py+28}" text-anchor="end" font-size="13">{x}</text>')
                if i==len(xx)-1: svg.append(f'<text x="{px+57}" y="319" text-anchor="middle" font-size="13">{y}</text>')
                cells.append(dict(mode=mode,case=name,axis_a=ax,value_a=x,axis_b=ay,value_b=y,candidate_normal=int(ok),ref_normal=int(good),paired_delta_ms=delta))
        svg.append(f'<text x="{x0+46}" y="345" font-size="13">가로 {escape(ay)}</text>')
    svg+=['<text x="28" y="379" font-size="13">녹색 후보 우위 · 붉은색 기준 우위 · 회색 공통 실패 또는 100ms 미만 차이</text></g></svg>']
    (out/"environment_heatmaps.svg").write_text("\n".join(svg)+"\n",encoding="utf-8",newline="\n")
    write_csv(out/"interaction_cells.csv",cells)


def summarize(out,groups,roster,frozen):
    strata=[]
    for key,items in groups.items():
        for kind in ("regular","fault","unmetered"):
            rows=[r for r in items if r["stratum"]==kind]
            ref=[r for r in groups[D_RATE.name] if r["stratum"]==kind]
            if rows: strata.append({"stratum":kind,**score(rows),**paired(rows,ref)})
    write_csv(out/"independent_strata.csv",strata)
    ref=[r for r in groups[D_RATE.name] if r["stratum"]=="regular"]
    baseline=score(ref)
    gates=[]
    for p in roster:
        if p.family=="reference": continue
        current=[r for r in groups[p.name] if r["stratum"]=="regular"]
        s=score(current); match=paired(current,ref)
        good=(s["normal"]>=baseline["normal"] and s["sub8"]>=baseline["sub8"] and
              all(s[k]<=baseline[k] for k in ("adjacent","departures","false_finish","violations")) and
              (s["normal"]>=baseline["normal"]+2 or (match["median_delta_ms"] is not None and match["median_delta_ms"]<=-MIN_GAIN)))
        gates.append(dict(**match,normal=s["normal"],sub8=s["sub8"],adjacent=s["adjacent"],departures=s["departures"],
                          false_finish=s["false_finish"],revision=p.ancestor,review_candidate=int(good)))
    write_csv(out/"independent_viability.csv",gates)
    condition=[]
    for rule in frozen["rules"]:
        case_names={c["name"] for c in frozen["independent"] if c["stratum"]=="regular" and supports(restore_case(c),rule)}
        rows=[r for r in groups[rule["policy"]] if r["case"] in case_names]
        if not rows:
            condition.append(dict(family=rule["family"],mode=rule["policy"],reference=D_RATE.name,n=0,common=0,median_delta_ms=None,
                gained=0,lost=0,better=0,worse=0,mean_penalty_delta=None,supported_dev=rule["supported"],replicated=0))
            continue
        ref=[r for r in groups[D_RATE.name] if r["case"] in case_names]
        timing=paired(rows,ref)
        condition.append(dict(family=rule["family"],**timing,supported_dev=rule["supported"],
                          replicated=int(bool(rule["supported"] and timing["n"]>=3 and timing["better"]>=2 and not timing["worse"]))))
    write_csv(out/"conditional_holdout.csv",condition)
    json_out(out/"decision.json",dict(global_review=[r["mode"] for r in gates if r["review_candidate"]],
        conditional_review=[r["mode"] for r in condition if r["replicated"]],field_installed=False,
        note="Virtual follow-up only; measurement and repeat trial still required"))


def lap_replays(pool,out,roster,cases,rows,selected):
    names={p.name:p for p in roster}
    ind=group(r[0] for r in rows)
    ref={r["case"]:r for r in ind[D_RATE.name]}
    strongest=min((p for p in roster if p.family!="reference"),key=lambda p:rank(score(ind[p.name])))
    targeted={r["case"]:r for r in ind[strongest.name]}
    favorable=next((k for k in ref if compare(targeted[k],ref[k])[3]>0),None)
    adverse=next((k for k in ref if compare(targeted[k],ref[k])[3]<0),None)
    upper=next((r["case"] for r in ref.values() if r["geometry"]=="upper25" and r["failure_segment"]=="upper_u"),None)
    winset=set(a for a in (favorable,adverse,upper) if a) or {cases[0].name}
    modes=list(dict.fromkeys([names["U-TURN"],D_RATE,strongest,names["B-decay100"],names["22-yellow-carry"]]))
    chosen=lap_batch(pool,modes,[c for c in cases if c.name in winset],"lap_replays",True)
    (out/"traces").mkdir(exist_ok=True)
    episodes=[]
    for row,trace,speeds,_ in chosen:
        assert row in ind[row["mode"]]
        rel=f'traces/{row["mode"]}--{row["case"]}.csv'
        write_csv(out/rel,trace)
        episodes.append((row,trace,speeds,rel))
    ordinary=[r[0] for r in rows]
    rollups,fails=aggregate(ordinary,[p.name for p in roster])
    write_csv(out/"aggregate.csv",rollups)
    if fails: write_csv(out/"failures.csv",fails)
    else: (out/"failures.csv").write_text("mode,segment,trials\n",encoding="utf-8")
    write_csv(out/"segment_speeds.csv",[r for a in rows for r in a[2]])
    build_report(out,TRACK_PATH,Track(TRACK_PATH),episodes,rollups,ordinary)
    path=out/"report.html"
    html=path.read_text(encoding="utf-8")
    headline='<p><a href="README.md">연구 결과</a> · <a href="environment_heatmaps.svg">환경 민감도</a> · <a href="corner_report.html">개별 코너 리플레이</a> · <a href="environment_rules.csv">동결 추천 기준</a> · <a href="measurement_priority.csv">계측 우선순위</a></p>'
    scores=[score(a) for a in ind.values()]+[score([r[0] for r in selected])]
    health=table(("모드","정상","<10초","<9초","<8초","<7초","<6초","실패 포함 평균 ms","보호 위반"),
                 ([r[k] for k in ("mode","normal","sub10","sub9","sub8","sub7","sub6","penalty_ms","violations")] for r in scores))
    html=html.replace("31번 폐쇄 루프 주행 비교","43-REVIVAL 주행 비교와 리플레이")
    html=html.replace('href="summary.csv"','href="independent.csv"').replace('href="manifest.json"','href="frozen.json"')
    html=html.replace("</nav>",headline+"</nav><section><h2>독립 복합 조건 30개</h2>"+health+"</section>",1)
    path.write_text(html,encoding="utf-8",newline="\n")


def corner_replays(pool,out,roster):
    names={p.name:p for p in roster}
    available={c.name:c for c in ofat()}
    work=[(p,Fixture(available[c],k,.74 if c=="upper_gap_px-low" else .63),True)
          for c,k in (("reverse_tau_ms-high",CORNERS[2]),("yaw_tau_ms-high",CORNERS[0]),("upper_gap_px-low",CORNERS[4]))
          for p in (D_RATE,names["U-TURN"],names["B-zero-inside"],names["C-PD-strong-only-reverse"],names["D-hold-IR30"])]
    ran=batch(pool,isolated,work,"corner_replays")
    (out/"corner_traces").mkdir(exist_ok=True)
    episodes=[]
    keys=("ms","x_px","y_px","yaw_deg_s","heading_deg","ir","req_left","req_right","pwm_left","pwm_right","enc_diff_mm_s","derivative")
    for r,trace in ran:
        href=f'corner_traces/{r["mode"]}--{r["case"]}.csv'
        write_csv(out/href,trace)
        episodes.append(dict(csv=href,summary=r,points=[[point[k] for k in keys] for point in trace]))
    code=Path(__file__).with_name("corner_view.html").read_text(encoding="utf-8")
    payload=json.dumps(dict(keys=keys,episodes=episodes),separators=(",",":"),ensure_ascii=True).replace("<","\\u003c")
    (out/"corner_report.html").write_text(code.replace("@@RUNS@@",payload),encoding="utf-8",newline="\n")


def holdout_report(pool,out,roster,cases,frozen,runs,selection,checksum):
    groups,_=record(out,"independent",runs)
    summarize(out,groups,roster,frozen)
    from .controller import policies
    environment_map(out,policies(),frozen)
    heatmap(out)
    lap_replays(pool,out,roster,cases,runs,selection)
    corner_replays(pool,out,policies())
    names=("simulator/controller43_revival_host.c","simulator/revival43/controller.py","simulator/revival43/conditions.py",
           "simulator/revival43/plant.py","simulator/revival43/trials.py","simulator/revival43/study.py",
           "simulator/revival43/reporting.py","simulator/revival43/verify.py","simulator/revival43/reassess.py",
           "track_model/centerline.csv","track_model/sensor_mask.png",
           "results/sim36/geometry/upper_only.png")
    json_out(out/"provenance.json",dict(base=BASE,common_board=BASE41,archive={"SAFE05":SAFE35,"TURN":TURN,**LEGACY_COMMITS},frozen_sha256=checksum,
        working_source_sha256={r:digest(ROOT/r) for r in names},normalization="legacy non-stripe request through archived 37 C drive",
        independent_conditions=len(cases),independent_runs=len(runs),control_tick_ms=1,truth_tick_ms=4))
