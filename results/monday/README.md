# 월요일 실험 근거 파일

| 단계 | 자료 |
| --- | --- |
| 결합 후보 | [비교 리포트](combined/report.html) · [요약](combined/summary.csv) · [편차별 응답](combined/response.csv) · [반전·복귀](combined/reversals.csv) · [결승](combined/finish.csv) · [커밋·설정](combined/manifest.json) |
| 통합 펌웨어 | [비교 리포트](integrated/report.html) · [요약](integrated/summary.csv) · [편차별 응답](integrated/response.csv) · [반전·복귀](integrated/reversals.csv) · [결승](integrated/finish.csv) · [커밋·설정](integrated/manifest.json) |
| 통합 설정 | [72개 설정](integrated/settings.csv) · [결승 방식별 호출](integrated/finish_variants.csv) · [버튼과 LED 트레이스](integrated/panel_trace.csv) |
| 입력 및 빌드 | [1ms 입력 CSV](inputs/) · [통합 빌드 로그](build.log) |

두 단계의 `traces/<모드>/<입력>.csv`에는 매 1ms의 IR, 요청·적용 PWM과 차이가 있다. `graphs/`에는 HTML이 참조하는 SVG가 있다. `response.csv`에서는 센서 편차가 나타내는 방향을 기준으로 바깥 PWM에서 안쪽 PWM을 뺀다. `summary.csv`의 좌우 차이는 항상 오른쪽에서 왼쪽을 뺀다. 두 파일 모두 부호를 유지한 평균과 절댓값 평균을 제공한다.

`reversals.csv`의 `resume_same`은 무출력 뒤 이전 구동 방향 복귀, `reverse`는 반대 방향 적용이다. 10ms 조건은 실제로 부호가 바뀐 이벤트에만 적용한다. `finish.csv`는 기존 판정으로 실행한 비교 입력이며, `finish_variants.csv`는 22 단독 판정과 28 보호를 설정 조합별로 비교한다.

[브랜치별 분석](../../docs/monday-results.md) · [실차 시험 순서와 조작법](../../docs/monday-field-guide.md)
