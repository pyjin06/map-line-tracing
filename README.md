# 15 · 반시계 코스 연속 속도 제어

05번의 16.5초 완주를 기준으로 만든 첫 주행용 실험이다. 보드에 올린 뒤 왼쪽 직선 중간 표식에서 사진 아래쪽을 향하게 놓는다. 정차 중 KEY3을 짧게 눌러 중앙에 맞춘 뒤 KEY1으로 출발한다. 출발부터 결승까지 촬영해 기존 05번과 비교한다.

## 영상에서 확인한 점

- 05번과 04번은 각각 현장 기록 16.5초로 완주했다. GTY는 18.17초였다. 05번 영상에서 상단 안쪽 U턴부터 마지막 왼쪽 직선에 들어가기까지 약 5초가 걸렸다.
- 02·03·06·12번 실패 영상은 모두 하단 U턴을 지나 상단 안쪽 U턴 부근에서 끝났다. 02번과 06번에서는 그곳에서 정지할 때 실제 결승에서 들리는 소리와 비슷한 소리가 녹음됐다. 조기 결승 판정 가능성이 있으나 원시 센서 기록은 없다.
- 14번 노랑(11)은 영상 기준 약 17초로 완주했다. 초록(10)과 보라(13) 영상은 결승 통과까지 담기지 않아 랩타임 비교에서 제외했다.

## 주행 방식

- 중앙 모드에서 선이 연속적으로 보이면 같은 전진 출력 목표를 유지하며 좌우 바퀴의 출력 차로 조향한다. 코스가 확인된 긴 직선에서는 목표 PWM이 최대 370까지 올라간다. 급한 조향에서는 바깥 바퀴의 출력 한도를 고려해 회전에 필요한 좌우 차이를 확보한다.
- 같은 주행의 안정된 직선에서 네 바퀴의 엔코더 기준을 잡는다. 전진 곡선에서 유효한 측정값들이 속도 저하를 가리키면 양쪽에 최대 18 PWM을 보탠다. 엔코더 기준을 얻기 전에도 IR 조향으로 주행한다.
- 상단 안쪽 U턴에서 오른쪽으로 이어지는 선을 읽으면 안쪽으로 조금 더 조향한다. 서로 떨어진 검은 선이 동시에 보이면 04번처럼 확인된 회전 쪽의 붙은 센서 쌍을 우선한다. 바깥 센서까지 치우치거나 선이 끊어지면 05번의 급회전·복구 제어를 사용한다.
- 결승은 기존처럼 네 센서가 모두 검정을 읽으면 판정한다. 영상에서는 상단 U턴을 실제로 통과하는지와 왼쪽 결승 표식에서 정지하는지를 함께 확인한다.

우선 비교할 실차 기준은 한 바퀴 16.5초다. 출력값은 초기 설정이며 실제 속도와 완주율은 실차에서 측정해야 한다.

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
