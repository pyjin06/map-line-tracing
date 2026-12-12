"""Report conditional map-scale combinations and demonstrate two non-identifiabilities."""

from dataclasses import asdict, replace

import numpy as np

from .plant import Plant


def equivalence(track,model):
    profiles=[model,replace(model,metric_gauge=.8),replace(model,metric_gauge=1.25),
              replace(model,turn_efficiency_gauge=.58)]
    cars=[Plant(m.config(),track.start,m) for m in profiles]
    disparities=[0.]*len(cars)
    for command,n in (((300,300),700),((310,140),390),((360,-180),220),((399,399),510),((0,0),400)):
        for _ in range(n):
            for car in cars: car.step(*command)
            reference=np.array((cars[0].x,cars[0].y,cars[0].h))
            for i,car in enumerate(cars):
                disparities[i]=max(disparities[i],float(np.max(abs(np.array((car.x,car.y,car.h))-reference))))
    return [dict(metric_gauge=m.metric_gauge,turn_efficiency=m.turn_efficiency_gauge,
                 top_speed_m_s=m.config().top_speed_m_s,map_m_per_px=m.config().map_m_per_px,
                 wheel_track_m=m.config().wheel_track_m,physical_sensor_pitch_mm=m.config().sensor_pitch_mm,
                 max_numeric_pose_difference=d)
            for m,d in zip(profiles,disparities)]


def tables(track,all_profiles,retained,reference,n_train,n_hold):
    constraints=[
        ("map_top_px_s","px/s","conditional_composite","top_speed_m_s / map_m_per_px","동기화한 PWM 300·399 직진 계측"),
        ("yaw_per_map_px","rad/map_px","conditional_composite","turn_efficiency * map_m_per_px / wheel_track_m","회전 중 실제 휠 속도와 각도"),
        ("curved_drag","fraction","conditional_assumption","선회 중 속도 저하와 미끄러짐·스티어링 상태를 혼동","직선·곡선 PWM과 엔코더 동시 계측"),
        ("xy_ratio","ratio","conditional_geometry","종이 사진 호모그래피와 실제 바닥 x/y 비율","바닥에서 독립적인 두 축 길이"),
        ("rise_ms","ms","not_separately_identified","모터 응답과 실제 PWM 시작을 30 Hz 영상에서 분리하기 어려움","고정 PWM 시작·정지와 동기화한 로그"),
        ("fall_ms","ms","not_separately_identified","저속 PWM·정지 반응과 카메라 스무딩을 분리하기 어려움","PWM 적용·정지와 시간 동기화"),
        ("coast_ms","ms","not_separately_identified","무출력과 자연 감속의 실제 시각 미계측","모터 적용 PWM 0과 바퀴 속도"),
        ("yaw_ms","ms","not_separately_identified","축 모호성·모터 응답과 결합","동기화 각도 및 실제 휠 속도"),
        ("skid","fraction","not_separately_identified","유효 윤거와 선회 효율에 결합","곡선의 치수와 좌우 속도/몸체 회전"),
        ("deadband","PWM","not_separately_identified","배터리·부하·노면·가속 시정수와 결합","정지에서 PWM 단계별 시작점"),
        ("pitch_px","map_px","conditional_optics","센서 pitch와 가상 스케일의 비율","각 센터 간 거리"),
        ("fore_px","map_px","conditional_optics","차축에서 센서 바까지의 거리를 가상 스케일로 나눈 값","차축·센서 바 위치"),
        ("map_m_per_px","m/px","not_identifiable","스케일 게이지. 영상의 종이 좌표에는 실제 거리 정보 없음","바닥 1m 눈금과 테이프 폭"),
        ("top_speed_m_s","m/s","not_identifiable","map_top_px_s와 실제 스케일의 곱","고정 PWM 399 정속의 실거리/시간"),
        ("wheel_track_m","m","not_identifiable","turn_efficiency와 동시에 변하면 동일 yaw 식","좌우 휠 중심 간 거리와 턴 전후 계측"),
        ("turn_efficiency","fraction","not_identifiable","유효 윤거·skid와 결합","보정된 휠 속도·차체 각속도"),
        ("wheel_diameter_and_cpr","mm/counts_per_rev","not_identifiable","실제 카운터/플래시 로그 없음","1m 카운트와 회전당 카운트"),
        ("camera_and_chassis_offset","map_px","not_identifiable","렌즈·높이·차체 중심 투영의 오차 구분 불가","바닥 기준점 4개 이상과 바닥 접촉선"),
    ]
    table=[]
    for key,unit,kind,reason,measure in constraints:
        tested=[getattr(p,key) for p in all_profiles if hasattr(p,key)]
        good=[getattr(p,key) for p in retained if hasattr(p,key) and kind.startswith("conditional")]
        table.append(dict(quantity=key,unit=unit,identifiability=kind,tested_min=min(tested,default=None),
                          tested_max=max(tested,default=None),retained_min=min(good,default=None),
                          retained_max=max(good,default=None),train_video_groups=n_train,holdout_videos=n_hold,
                          reason=reason,needed_measurement=measure))
    return table,dict(identifiability=table,gauge_equivalence=equivalence(track,reference),
                      retained_models=[asdict(p) for p in retained])
