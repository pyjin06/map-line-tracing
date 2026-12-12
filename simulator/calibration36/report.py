"""Render the calibration results and the provenance needed to interpret them."""

import csv
from html import escape
import math

from controller import ROOT


def read(path):
    with path.open(encoding="utf-8-sig",newline="") as f:
        return list(csv.DictReader(f))


def table(headers, rows):
    def td(tag,value):
        return f"<{tag}>{escape(str(value) if value is not None and value!='' else '—')}</{tag}>"
    return ("<div class=table><table><thead><tr>"+"".join(td("th",h) for h in headers)+"</tr></thead><tbody>"+
            "".join("<tr>"+"".join(td("td",v) for v in row)+"</tr>" for row in rows)+"</tbody></table></div>")


def fmt(x,n=3):
    try:
        f=float(x)
        return f"{f:.{n}f}" if math.isfinite(f) else "—"
    except (TypeError,ValueError):
        return "—"


PALETTE={"nominal":"#4b5567", "train_consensus":"#04776a", "supplied_consensus":"#2563b1",
         "upper_only":"#a44c05", "lower_only":"#7445a7", "video":"#a02840"}


def gap_figure(out):
    names=("nominal","supplied_consensus","train_consensus","upper_only","lower_only")
    rows=read(out/"geometry_gap.csv")
    lines=['<svg xmlns="http://www.w3.org/2000/svg" width="840" height="420" viewBox="0 0 840 420">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="system-ui,sans-serif" fill="#202a3b" font-size="13">',
           '<text x="65" y="34" font-size="18">Upper U and adjacent return tape</text>']
    x=lambda y:65+(float(y)-360)*4.75
    y=lambda p:320-float(p)*3.15
    for tick in (0,20,40,60,80):
        q=y(tick)
        lines.extend((f'<line x1="65" y1="{q}" x2="778" y2="{q}" stroke="#e2e7ee"/>',
                      f'<text x="55" y="{q+4}" text-anchor="end">{tick}</text>'))
    for tick in (360,390,420,450,480,510):
        lines.append(f'<text x="{x(tick)}" y="340" text-anchor="middle">{tick}</text>')
    lines.append('<text x="425" y="365" text-anchor="middle">Map row (px)</text>')
    lines.append('<text transform="translate(19,202) rotate(-90)" text-anchor="middle">Horizontal edge gap (map px)</text>')
    for i,key in enumerate(names):
        points=" ".join(f'{x(r["y_px"]):.2f},{y(r["edge_gap_px"]):.2f}' for r in rows if r["geometry"]==key)
        color=PALETTE[key]
        dash=' stroke-dasharray="7 4"' if key in ("upper_only","lower_only") else ""
        lines.append(f'<polyline points="{points}" stroke="{color}" stroke-width="2.1" fill="none"{dash}/>')
        pos=65+i*153
        lines.append(f'<path d="M {pos} 391 h 21" stroke="{color}" stroke-width="3"{dash}/>')
        lines.append(f'<text x="{pos+27}" y="396">{key}</text>')
    lines.append('</g></svg>')
    (out/"upper_gap.svg").write_text("\n".join(lines),encoding="utf-8",newline="\n")


def overlay(out,decisions):
    # Canvas geometry stays in the original 640 x 1600 ordered map coordinates.
    videos=("V18","V06")
    center=read(ROOT/"track_model/centerline.csv")
    candidates=[d["model"] for d in decisions]
    fields=("video","nominal","upper_only",*candidates[:1])
    extra_color="#947100"
    paths=[]
    back=" ".join(f'{p["x_px"]},{p["y_px"]}' for p in center[::5])
    for i,vid in enumerate(videos):
        paths.append(f'<g transform="translate({i*360},39) scale(.50)"><polyline points="{back}" stroke="#d9e1ec" stroke-width="16" fill="none"/>')
        for key in fields:
            f=out/"traces"/f"{key}--{vid}.csv"
            if not f.exists():
                continue
            span=[]
            parts=[]
            previous=None
            for p in read(f):
                t=float(p["time_s"])
                if previous is not None and t-previous>.05:
                    if len(span)>1: parts.append(span)
                    span=[]
                if p["ordered_fit"]=="1":
                    span.append(f'{p["x_map_px"]},{p["y_map_px"]}')
                else:
                    if len(span)>1: parts.append(span)
                    span=[]
                previous=t
            if len(span)>1: parts.append(span)
            color=PALETTE.get(key,extra_color)
            for line in parts:
                paths.append(f'<polyline points="{" ".join(line)}" stroke="{color}" stroke-width="4" opacity=".9" fill="none"/>')
        paths.append('</g>')
        paths.append(f'<text x="{i*360+22}" y="28">{vid} · {"development" if i==0 else "held-out purple"}</text>')
    for i,key in enumerate(fields):
        paths.append(f'<line x1="{20+i*173}" y1="857" x2="{40+i*173}" y2="857" stroke="{PALETTE.get(key,extra_color)}" stroke-width="3"/>')
        paths.append(f'<text x="{45+i*173}" y="861">{key}</text>')
    text=('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 720 880" width="720" height="880">'
          '<rect width="720" height="880" fill="white"/><g font-family="system-ui,sans-serif" font-size="13" fill="#202a3b">'
          +"\n".join(paths)+'</g></svg>')
    (out/"paths.svg").write_text(text,encoding="utf-8",newline="\n")


def build_report(out,manifest,pooled,decisions):
    gap_figure(out)
    overlay(out,decisions)
    group=table(("형상·모델", "영상 집합", "그룹 수", "비교 구간", "전체 손실 ↓", "최악 그룹 ↓"),
                ((r["model"], {"train":"개발","holdout":"홀드아웃"}[r["split"]],r["groups"],
                  f'{r["matched_sections"]}/{r["sections"]}',fmt(r["loss"]),fmt(r["worst_group"])) for r in pooled))
    decision=table(("고정한 후보", "개발 손실 감소 %", "홀드아웃 손실 감소 %", "최악 홀드아웃 그룹", "채택"),
                   ((r["model"],fmt(r["train_improvement_percent"],1),fmt(r["holdout_improvement_percent"],1),
                     fmt(r["worst_holdout_group"]),"유지" if int(r["accepted"]) else "기각") for r in decisions))
    rows=read(out/"geometry_audit.csv")
    geom=table(("형상", "상단 edge gap (map px)","상단 센터 최소 (map px)","순서 지점 지지율", "결승 마스크 겹침", "형상 검사"),
               ((r["geometry"],r["upper_edge_gap_px"],r["upper_center_gap_px"],
                 fmt(100*float(r["ordered_station_coverage"]),1)+"%",fmt(100*float(r["stripe_overlap"]),1)+"%",
                 "통과" if r["fit_eligible"]=="1" else "진단 전용") for r in rows))
    hold_rows=read(out/"holdout.csv")
    hold=table(("영상", "모델", "비교 구간", "영상 상단 인접 정지", "가상 종료 구간", "손실 ↓"),
               ((r["video"],r["model"],f'{r["matched_sections"]}/{r["sections"]}',
                 "관측" if r["expected_upper_adjacent"]=="1" else "—",r["modeled_event_section"],fmt(r["loss"]))
                for r in hold_rows if r["model"] in ("nominal","train_consensus","upper_only",*(d["model"] for d in decisions[:2]))))
    acceptance=", ".join(manifest["accepted_models"]) or "채택 후보 없음"
    counts=manifest["intake"]
    regression=manifest["branch35_host_regression"]
    text=f'''<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>36번 영상 기반 시뮬레이터 보정</title><style>
body{{margin:0;background:#f5f7fa;color:#172639;font:16px/1.65 system-ui,sans-serif}} main{{max-width:1120px;margin:auto;padding:43px 23px}} h1{{font-size:2.3rem;margin:.35em 0}} h2{{font-size:1.55rem;margin-top:1.8em}} p{{max-width:85ch}} a{{color:#06588b}} section{{background:white;border:1px solid #dce4ed;border-radius:8px;padding:17px 24px;margin:18px 0}} section h2{{margin-top:.4em}} .table{{overflow-x:auto;margin:15px 0}} table{{border-collapse:collapse;width:100%;font-size:.9rem}} th,td{{text-align:left;vertical-align:top;padding:7px 9px;border-bottom:1px solid #e0e6ee}} th{{background:#edf3f8}} img{{max-width:100%;height:auto;border:1px solid #e0e6ee}} nav{{display:flex;gap:16px;flex-wrap:wrap;margin:15px 0}} code{{overflow-wrap:anywhere}} </style></head>
<body><main><h1>36번 영상 기반 시뮬레이터 보정</h1>
<p><strong>{escape(acceptance)}</strong> · 35번 C와 업로드용 이미지를 유지하면서, 영상에 관측된 지도 단위의 궤적과 구간별 움직임을 비교했다.</p>
<nav><a href="#geometry">형상</a><a href="#results">보정·홀드아웃</a><a href="#signals">30Hz 관측</a><a href="#field">현장 계측</a></nav>
<section><h2>자료 범위</h2><p>{counts['videos']}개 영상의 {counts['frames']:,}프레임 가운데 검토 구간 {counts['drive']:,}개와 자동 추적 수용 {counts['eligible_after_camera']:,}개를 대조했다. 플래시 파일은 파일명에서 추정했고 영상의 RaceTimer 정답은 확인되지 않았다. 04·05는 하나의 무게로 묶었다. 22 보라 V06, 22 MAP V14, 06 V19와 늦게 시작한 V11은 조정에 사용하지 않았다. 각진 V15, 23번, 브랜치를 알 수 없는 두 영상 및 12·14 EXIT 카운터 미기록은 별도로 표기했다.</p>
<p>35번 회귀에서 PWM·결승·상태 출력 {regression['legacy_compared_samples']:,}표본이 일치했다. 직접 반전 {regression['direct_reversals']:,}건의 최소 연속 무출력은 {regression['minimum_direct_off_ms']:.0f}ms였으며, 위반은 {regression['direct_violations']}건이었다.</p>
<p><a href="manifest.json">소스·입력 해시</a> · <a href="camera_audit.csv">카메라·수동 검증</a> · <a href="mapping.csv">영상·펌웨어 연결</a> · <a href="legacy_nominal_replay.csv">20개 C 재생 대조</a> · <a href="regression35.json">35번 회귀</a></p></section>
<section id="geometry"><h2>원본과 영상 형상</h2><p>상단 가장자리 간격은 원본 36 map px, 둥근 개별 영상 17–23 map px, 제공 합의 25 map px였다. 상단 인접 복귀선 근처 정지는 {counts['upper_adjacent_stop_videos']}개 영상에서 관측됐다. 실제 IR 입력과 결승 API 호출은 영상에서 확인할 수 없다.</p>
<p>시작점에 연결된 순서 지점과 결승선 겹침을 검사했다. 상단·하단의 경계 교체는 관측 픽셀만 썼다. 별도의 폭 민감도 실험은 피복 가장자리만 2px씩 이동하고 결승 띠와 좌표 스케일을 유지했다. 모든 후보는 가상 IR 마스크만 바꾼다. 진척과 결승은 공통의 원본 중심선 순서와 결승 마스크에서 평가한다.</p>
<img src="upper_gap.svg" alt="지도 높이별 상단 두 테이프의 가장자리 간격"><p><a href="geometry_audit.csv">연결성·시작점·결승 점검</a> · <a href="individual_geometry_replays.csv">개별 마스크 재생</a> · <a href="geometry_stations.csv">구간별 폭과 중심 오프셋</a> · <a href="geometry/V15.png">각진 V15</a></p>{geom}</section>
<section id="results"><h2>단계별 적합과 홀드아웃</h2><p>손실에는 순서가 맞는 구간에서의 지도상 자세, 구간 시간, 속도·가속·조건부 각속도 분위수와 사건 위치·순서가 들어간다. 구간을 놓친 실행은 고정 손실을 받는다. 물리 후보의 채택 기준은 개발 손실 2.5% 이상, 홀드아웃 손실 2% 이상 감소, 최악 그룹이 기준의 105% 이하 및 구간 대조율이 기준의 85% 이상이다. 전체 영상 합의 마스크와 단일 요인 변화는 진단용이다.</p>
<p>04·05 영상의 차체 재통과 간격은 16.59·16.76초, 원본 C의 명목 가상 센서 기록은 8.740·8.808초였다. 이전 05 구간 관측에서도 영상/가상 속도 비율은 하단 U턴 0.40배, 상단 U턴 0.50배, 가운데 직선 1.37배였다. 22 보라가 영상에서 상단 복귀선 옆에 정지한 동안 원본 가상 재생은 진행률 87.82%의 제한 시간에 종료됐다.</p>{group}{decision}
<p><a href="fit_inputs.csv">구간별 입력과 제외 근거</a> · <a href="calibration_candidates.csv">탐색한 전체 물리 가정</a> · <a href="baseline_vs_calibrated.csv">영상별 결과</a> · <a href="holdout.csv">홀드아웃 CSV</a> · <a href="comparison_segments.csv">구간별 오차</a> · <a href="archived_reference_speeds.csv">제공된 구간 속도 대조</a> · <a href="isolated_physical_sensitivity.csv">x/y 비율·최고속도 민감도</a> · <a href="parameter_identifiability.csv">식별 가능 범위</a></p>{hold}</section>
<section id="signals"><h2>차체 궤적과 관측 오차</h2><p>1ms 모형을 30Hz에 맞추고 위치 13프레임, 축 11프레임의 2차 Savitzky–Golay 필터를 동일하게 적용했다. 색이 끊긴 곳은 시작·끝, 관측 누락 또는 순서가 모호했던 곳이다. 전진 방향은 장축과 이동 방향이 일치하는 표본에서만 추정했다. 영상 장축과 위치는 10ms 무출력 동작의 직접 계측에 쓰지 않았다.</p>
<img src="paths.svg" alt="05번 영상과 22번 보라 영상의 실차·가상 차체 궤적"><p><a href="traces/video--V18.csv">05 실차 30Hz</a> · <a href="traces/nominal--V18.csv">05 기준 30Hz</a> · <a href="traces/video--V06.csv">22 보라 실차 30Hz</a> · <a href="traces/nominal--V06.csv">22 보라 기준 30Hz</a> · <a href="traces/">전체 대표 trace</a></p></section>
<section id="field"><h2>월요일 측정</h2><p>35번 HEX로 BC300, U-TURN, 보정한 ENC-L을 반복하고 공식 계측과 영상 시간을 분리한다. 바닥 1m 눈금과 상단 가장자리 간격, 테이프 폭, 센서 바 앞거리·pitch와 휠 중심 간 폭을 측정한다. 카메라 영상에는 바닥 접촉점과 네 개 이상의 바닥 기준점을 남긴다. 같은 차량·배터리에서 고정 PWM 300과 399의 시작·정속·정지, 타임스탬프가 맞는 실제 적용 PWM과 엔코더를 기록한다. 공식 순위를 비교할 35번 실차 영상은 아직 없다.</p>
<p><a href="../../docs/branch36-measurement.md">36번 현장 계측표</a> · <a href="../../docs/branch35-field-guide.md">35번 현장 시험표</a> · <a href="../../results/sim35/hex_manifest.json">기존 업로드용 이미지와 SHA-256</a> · <a href="parameter_identifiability.json">척도 혼동과 동일 궤적 실험</a></p></section></main></body></html>'''
    (out/"report.html").write_text(text,encoding="utf-8",newline="\n")
