# 12 · 한 바퀴 학습·코너 예측

**이번 실험** — 첫 완주에서 직선·좌우 커브 순서와 엔코더 진행량을 저장해 다음 주행의 코너 진입 전에 속도를 낮춘다.

**비교 대상** — 10 및 12 첫 주행

## 이 브랜치에서 할 일

중앙 모드로 완주하고 초록+파랑 LED를 확인한다. 전원을 유지한 채 같은 출발점에서 재주행해 감속 위치와 OLED 기록을 비교한다.

[조작과 기록 방법](FIELD_PREVIEW.md)

## 현장 시험 순서

1. 같은 배터리 조건과 중앙 추종(X=0)에서 GTY로 먼저 달려 오늘의 OLED 기록을 남긴다. 출발 위치는 왼쪽 직선 중간 표식, 방향은 사진 아래쪽이다.
2. 14를 올려 10 → 11 → 13 → 13 → 11 → 10 순으로 비교한다. 매번 완주 여부, OLED 시간, 첫 이탈 위치를 적는다. 후보는 반복 완주한 모드 중 중앙값이 가장 짧은 것으로 고른다.
3. 시간이 남으면 관찰한 문제에 맞춰 하나를 고른다. 직선 가속은 01·02, 인접 라인이나 S자 전환은 03·04, 코너 진입 속도는 05·06을 비교한다. 같은 코스에서 연속 주행할 수 있으면 07·08·12, 손실 구간을 수치로 확인하려면 09를 쓴다.
4. 고른 후보와 GTY를 번갈아 다시 달린다. 8초 목표는 실제로 라인을 따라 완주한 시도의 OLED 기록으로 판단한다.

| 브랜치/모드 | 학습 전·후 | 실제 완주 | OLED 시간 | 첫 이탈 위치 또는 관찰 |
|---|---|---|---|---|
| | | | | |

## 실험 브랜치 찾기

| 번호 | 실험 | 번호 | 실험 |
|---|---|---|---|
| [01](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/01-launch) | 출발 직선 가속 | [08](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/08-rolling-learn) | 06 + 07 |
| [02](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/02-ramp) | 중앙 복귀 후 빠른 재가속 | [09](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/09-telemetry) | 08의 구간별 원인 진단 |
| [03](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/03-s-turn) | S자 조향 전환 | [10](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/10-sensor-pace) | IR 신뢰도 기반 속도 |
| [04](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/04-hairpin) | 인접 라인 오인식 억제 | [11](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/11-progressive-corner) | 코너 안쪽 바퀴 점진 감속 |
| [05](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/05-ccw-map) | 반시계 맵 구간별 제어 | [12](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/12-lap-preview) | 한 바퀴 학습·코너 예측 |
| [06](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/06-rolling) | 전진 코너링 | [13](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/13-corner-exit) | 코너 탈출 흔들림 보정 |
| [07](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/07-encoder-learn) | 두 직선 거리 학습 | [14](https://github.com/pyjin06/map-line-tracing/tree/pyj-exp/14-field-compare) | 10·11·13 현장 비교 |
