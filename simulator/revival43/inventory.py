"""Trace historical decisions to Git and the archived video evidence."""

import hashlib
import re

from handoff41 import read_csv
from run import source_bytes
from simulate import write_csv

from .controller import BASE, LEGACY_COMMITS, ROOT, TURN, archives


# The historical record describes what happened. The final entry in each
# tuple is a separate causal hypothesis to test, not a past observation.
EARLY={
 "01":("launch", "중앙 240ms 뒤 출발 PWM355", "반복 계측 미확보", "모터 상승과 센서 앞거리가 첫 코너 진입을 좌우"),
 "02":("ramp", "중앙 복귀 확인 210→160ms", "V13 상단 부근 정지", "모터 상승이 느릴 때 미리 올린 출력이 이득"),
 "03":("s-turn", "반대 방향 확정 40→32ms", "V16 구간 촬영에서 상단 인접선 이탈", "읽기 지연이 길 때인지 과회전 교정을 놓쳤는지 분리"),
 "04":("hairpin", "떨어진 바깥 검출보다 안쪽 인접 센서 우선", "V17 기하 완주 16.589초", "인접 간격이 작을 때 불확실한 비트 선택이 중요"),
 "05":("CCW map", "반시계 순서별 직선·코너 속도", "V18 기하 완주 16.758초, 사용자가 16.5초 보고", "속도 기준과 10ms 반전 적용의 영향 분리"),
 "06":("rolling", "같은 쪽 인접 센서에서 양쪽 정회전", "V19 상단 인접선에서 정지", "역회전 응답이 느리고 센서가 앞에 있을 때 경쟁력"),
 "07":("encoder learn", "출발·복귀 직선의 이전 회차 거리 저장", "연속 계측·확인 자료 부족", "회차 간 스케일 안정성이 선행 제어의 전제"),
 "08":("rolling learn", "전진 코너와 이전 직선 거리 결합", "분리된 실차 결과 미확보", "직선 이득과 U턴 손실을 분리"),
 "09":("telemetry", "08에 구간·역회전·미검출 시간 계측", "독립 조향 전략으로 분리하지 않음", "기존 기록을 재생 비교 근거로 사용"),
 "10":("sensor pace", "중앙 신뢰도 기반 전진 출력", "14 SENSOR 영상 상단 정지", "센서 폭·시점 편차가 신뢰 조건에 영향"),
 "11":("progressive", "강한 동일 방향 지속 중 안쪽 전진 감속", "14 PROGRESSIVE 영상 전체 경로 관찰, 타이머 미확인", "느린 응답에서 확인 대기가 효율적인지 검정"),
 "12":("lap preview", "완주 후 엔코더 진행으로 다음 랩 예측", "V08 상단 정지, 36 재생 zero-counter", "학습 이력 부재와 물리 제약 구분"),
 "13":("exit", "중앙 재검출 후 잔류 차동을 보정", "14 EXIT의 영상 실패, 36 재생 zero-counter", "빠른 재가속 전에 회전량을 감쇠하는 편이 유리할 수 있음"),
 "14":("field comparison", "10·11·13과 8회 기록을 한 HEX에서 선택", "영상의 모드 매핑은 파일명 추정", "동일 조건에서 센서·진입·탈출 효과 각각 비교"),
 "15":("continuous pace", "중간 곡선 정회전 속도와 상단 포켓 조정", "제어 교체 전후 직접 대조 부족", "역회전 응답 차이에 따른 정회전 장점 분리"),
 "16":("sprint", "원시 IR, 바깥 바퀴 최대 출력", "V04 하단 이후 이탈", "감속·yaw 지연에서 큰 진입 속도가 오버슈트 유발"),
 "17":("early pivot", "급회전 IR 조건에 초기 피벗", "V05 상단 굽이 바깥으로 이탈", "요청과 실제 역회전까지 걸린 시간 분리"),
 "18":("sensor pivot", "안쪽 재검출까지 급커브 역회전 유지", "확인된 반복 정상 계측 기록 없음", "차동 지연과 조기 과회전에서 결과의 부호가 달라질 수 있음"),
 "19":("fast response", "1ms 샘플, 첫 바깥 인접 비트 즉시 반응", "V12 상단 정지, 36 가상 완주 9.616초", "전환 지연을 줄인 효과와 노이즈 민감도 분리"),
 "20":("corner carry", "회전 실마리가 지속될 때 전진 구동 유지", "22 CARRY의 영상은 복귀선 도달, 정상 계측 미확인", "역회전 느린 경우와 충분한 U턴 반경에서 재검정"),
 "21":("max response", "원시 센서에 최대 PWM 차동 적용", "22 MAX 재생·영상에서 상단 문제", "보호·관성·트랙 간격을 독립 비교"),
 "22":("five-mode lab", "MAP05·MAX·CARRY·FORWARD_PD·ADAPTIVE", "활성 색과 실제 플래시 출처를 영상에서 확정할 수 없음", "색별 요청을 동일 보호 아래에서 비교"),
 "23":("purple relay", "하단 MAX, 상단 CARRY 전환", "V07 하단 U턴 정지. 모드 불명", "실제 상단 근거와 조기 구간 오인식의 영향"),
 "24":("sensor/course hybrid", "국소 센서 모드와 코스 기반 모드, 결승 띠 보완", "코스 신뢰 및 반복 결과 부족", "결승 로직을 고정한 조향 차이 조사"),
 "25":("run trace", "24 조향 주변 IR·PWM·엔코더 로그", "USB 재연결 뒤 ReadLine 시간초과 보고", "기록 실패와 조향 판단을 분리"),
 "26":("purple trace", "보라 조향과 로그 저장 경로 수정", "추출 품질 한계로 실차 대응량 미확정", "과거 로그 도구는 현행 37 검증의 비교 근거"),
 "27":("encoder turn", "좌우 엔코더 속도 차를 회전에 사용", "바퀴 차동과 차체 yaw 관계 미실측", "높은 yaw 지연·차동 정보가 좋은 환경에서 비교"),
 "28":("stripe guard", "보라 조향의 결승 조건·직선 상한 별도 후보", "V15 별도 각진 트랙, 원본과 혼합할 수 없음", "기존 22 결승 호출로 조향 우위만 따로 비교"),
 "29":("reverse guard / BD", "반전 보호, 작은 편차 정회전, 2·4·6ms 후 역회전", "고정 IR 이득과 실제 코스 조향력 간 거래", "빠른 엔코더 응답과 큰 각 코너에서 최적 확인 시간 변화"),
}

LATE={
 "30":("coarse course", "Inc/course_control.h", "IR 순서 상태", "출발 직선 흔들림을 코너로 해석해 432ms에 폴백", "보수적 구간 제한이 상단 인접선 오인을 줄이는지"),
 "31":("closed loop", "simulator/vehicle.py", "차체 및 광학 가상 모델", "05와 B+C 19/21, B와 UPPER-U 3/21", "모델 가정이 바뀌면 순위도 달라지는지"),
 "32":("multilevel trend", "Inc/steering32.h", "단계형 센서 조향·확인 시간", "빠른 고정 역회전은 일부 조건에서 과민", "추세가 지연된 센서에 유효한지"),
 "33":("adaptive / SAFE05", "Inc/adaptive33.h", "중앙 가속·이력 감속 및 기존 05 보호", "후속 AC·ABC에서 홀드아웃 차이", "재가속 시점과 물리 상승 따로 비교"),
 "34":("encoder course", "Inc/course34.h", "오도메트리와 IR 구간", "ABC·ENC 정상 각 10/12, 원시 54.7→보정 73.1mm", "작은 축척 오차일 때만 위치 기반 이득이 있는지"),
 "35":("U-TURN / ENC-L", "Inc/steering35.h", "국소 U 상태와 차동 속도 보조", "최종 35에서도 상단 실패와 좁은 마스크 민감도", "단계 종료 전후 차동과 재가속 제어"),
 "36":("video calibration", "results/sim36/README.md", "원본·영상 형상·물리 피팅", "동결 모델의 새 영상 오차가 증가", "원본과 25px 상단 가설 분리"),
 "37":("telemetry / protected loop", "Src/telemetry37.c", "10ms RAM 로그, UART·SWD, 동일 조향", "정상 정보 수집과 역회전 동특성은 별도", "실측 우선순위와 실제 해상도 확인"),
 "38":("entry interventions", "Inc/corner38.h", "시간·오도메트리·IR 기울기 선제 진입", "U-TURN·time430·odom415 각 8/12, 독립 채택 없음", "느린 감속·긴 관성에서 순위 역전 탐색"),
 "39":("map profile", "results/sim41/reference/README39.md", "곡률 기반 계획", "이상 참조 6.23초로 폐쇄 루프 미검증", "물리 응답·엄격한 결승 조건과 독립 대조"),
 "40":("Oracle", "results/sim41/reference/README40.md", "정답 위치·방향 사용", "정상 계측 기준, 위치 편향에 민감", "진단용 성능 상한으로만 참조"),
 "41":("map-speed", "simulator/trial41.py", "위치 기반 전진 출력 보조", "위치 정답 보조도 독립 기준에 못 미침", "엔코더와 센서 기하가 달라질 때 보수적 상한 검정"),
 "42":("continuous steering", "simulator/steering42.h", "전진 PD·감쇠 유지·차동 속도 피드백", "FORWARD_PD 0/12, C-PD 6/12, D-rate 8/12", "연속 PWM의 이득과 센서 양자화의 비용 분리"),
 "43-AI":("AI imitation", "results/ai43/README.md", "IR/엔코더로 Oracle 모방", "센서 학생 6초 미만 0, 교사의 직전 PWM 의존", "물리 보정 전 재학습보다 관측 신뢰 측정"),
 "43-TURN":("turn commitment", "results/turn43/README.md", "중앙 유지·입력 무시·차동 거리", "신규 채택 0, D-rate 18/32", "느린 yaw와 빠른 yaw에서 원본 후보의 순위 비교"),
 "43-LOCALIZATION":("localization", "results/loc43/README.md", "확률 위치 추정·정답 상태 교체", "진행 MAE 70.5→48.2px, 추정 Oracle 4/30", "코너 앞 s와 방향 오차가 충분히 작아진 뒤 전력 보조 재평가"),
 "43-FIELD":("field measurement", "field43/model.py", "실측 개루프 보정과 홀드아웃", "합성 검증으로 현장 물리 상수는 미확정", "실측 fit.json의 식별 파라미터만 사용"),
}


def symbols(data):
    functions=re.findall(r"^static(?: inline)? [\w *]+? (\w+)\([^;{}]*\)\s*\{",data,re.M)
    matched=[name for name in functions if re.search(r"drive|safe|turn|steer|course|follow|curve|pivot|recover|finish|launch|pwm|encoder|sample",name,re.I)]
    return "|".join(matched[:12])


def inventory(out):
    refs=archives()
    historical=read_csv(ROOT/"results/sim36/legacy_nominal_replay.csv")
    videos=read_csv(ROOT/"results/sim36/mapping.csv")
    rows=[]
    def add(id,branch,sha,tag,impl,old,hypothesis,path,scope):
        data=source_bytes(sha,path)
        related=[r for r in historical if r["controller"].split("-")[0]==id]
        matched=[r for r in videos if r["controller"].split("-")[0]==id]
        rows.append(dict(study=id,strategy=tag,branch=branch,commit=sha,source=path,
           source_sha256=hashlib.sha256(data).hexdigest(),source_functions=symbols(data.decode("utf-8-sig")),implementation=impl,
           prior_outcome_or_limit=old,archived_replay="|".join(f'{r["controller"]}:{r["nominal_sensor_lap_ms"] or r["end_reason"]}' for r in related),
           observed_video_ids="|".join(dict.fromkeys(r["video"] for r in matched)),
           video_attribution="filename/geometry; official timer and flash identity separate" if matched else "",
           revival_hypothesis=hypothesis,experiment_scope=scope))
    run_early={"01","02","05","06","11","13","16","17","18","19","20","21","22","23","29"}
    for key,(tag,impl,old,hypothesis) in EARLY.items():
        branch,sha=refs[key]
        sha=LEGACY_COMMITS.get(key,sha)
        add(key,branch,sha,tag,impl,old,hypothesis,"Src/main.c","original and common-37" if key in run_early else "source and historical evidence")
    sub=("22-MAP05","22-MAX21","22-CARRY20","22-FORWARD-PD","22-ADAPTIVE","29-BD2","29-BD4","29-BD6")
    for tag in sub:
        branch=refs[tag[:2]][0]; sha=LEGACY_COMMITS[tag[:2]]
        impl={"22-MAP05":"초록, 중앙·경로 PD가 있는 05 프로필", "22-MAX21":"보라, 최대 차동", "22-CARRY20":"노랑, 전진 유지",
              "22-FORWARD-PD":"청록, 다수결 대비 원시 센서 오차와 최소 양 PWM", "22-ADAPTIVE":"흰색, 가변 곡선 제어"}.get(tag,"같은 안쪽 IR 지속 후 역회전")
        add(tag,branch,sha,tag,impl,"36 또는 42 계측 기준 참조","공통 보호에서 방향 지연과 실제 조향력 분리","Src/main.c","original and common-37")
    siblings={"43-AI":("pyj-exp/43-ai-steering","f696cc565a38b24e198ed93ea3306bdad7216fa8"),
              "43-TURN":("pyj-exp/43-turn-commitment",TURN),
              "43-LOCALIZATION":("pyj-exp/43-localization","4251ff028d44546d912533964e69177cdbae47b4"),
              "43-FIELD":("pyj-exp/43-field-analysis-ready",BASE)}
    for key,(tag,path,impl,old,hypothesis) in LATE.items():
        branch,sha=siblings[key] if key in siblings else refs["41" if key in ("39","40") else key]
        sha=LEGACY_COMMITS.get(key,sha)
        # corner38.h was published with 38, even though its mock builds use 37 main.
        scope="common C, causal policy comparison" if key in ("30","32","33","34","35","38","42","43-TURN") else "reference reviewed"
        add(key,branch,sha,tag,impl,old,hypothesis,path,scope)
    write_csv(out/"revival_inventory.csv",rows)
    print(f"Reviewed {len(rows)} source/strategy records",flush=True)
