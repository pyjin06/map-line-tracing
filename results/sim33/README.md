# 33번 실차 통합판과 가변 속도 검증

32번 기준은 `53637dbbcbac550f73d011e368f5e716d4611b71`이다. STM32 두 이미지, 고정 IR 재생 및 폐쇄 루프 검증에 사용한 코드는 `6c58f08edb9ea9df40eb42f58c76821b58fc4995`다. 트랙 이미지, 중심선, 결승 마스크는 32번과 동일하다. 제어에는 가상 IR 네 비트와 tick만 입력한다. 위치·센터라인·실제 결승 마스크는 평가에 사용한다.

## 독립 차량 조건 10개

| 실차 모드 | 유효 랩 | 정상 계측 | 조기 호출 | 정상 계측 중앙값 |
| --- | ---: | ---: | ---: | ---: |
| SAFE05 | 6/10 | 6/10 | 2 | 10.372초 |
| BC300 | 7/10 | 6/10 | 2 | 8.307초 |
| BC399 | 8/10 | 8/10 | 1 | 9.389초 |
| TREND | 3/10 | 3/10 | 0 | 6.848초 |
| MAP-U | 7/10 | 7/10 | 2 | 9.768초 |
| ADAPTIVE | 5/10 | 5/10 | 1 | 8.150초 |

유효 랩은 진행 순서와 경로가 유효한 경우다. 정상 계측에는 유효 랩과 결승 마스크에서의 호출이 모두 필요하다. 표의 중앙값은 정상 계측한 실행만 집계한다. 자동 탐색은 미완주·오계측 실행에 32초를 부과하고 반전 보호, 정상 계측, 유효 랩, 인접 라인, 조건별 성공 순으로 우선순위를 둔다. BC300은 독립 조건에서 인접 라인 진입이 0건이었다. ADAPTIVE 실패는 하단 왼쪽 굽이와 상단 U턴에서 각각 2건이었다. [정상 계측 집계](holdout_scores.csv) · [경로 집계](aggregate.csv) · [실행별 결과](summary.csv) · [실패 위치](failures.csv)

## 어떤 요소가 도움이 됐나

동일한 기본 튜닝에서 센서만 보는 A가 3/10, 중앙 안정성 추가 AB가 6/10, 조향 이력 추가 AC가 8/10, 둘 다 추가한 ABC가 8/10을 정상 계측했다. 정상 계측 중앙값은 각각 7.091초, 7.928초, 7.839초, 7.949초다. A의 중앙값은 세 번의 성공 기록에 해당한다. 이력 감속은 새 가상 차량에서 유망했으며, 이번 HEX에 들어간 ADAPTIVE는 훈련에서 선택한 AB 설정이다.

훈련용 6개 조건 중 3개에서 48개 초깃값을 평가한 뒤 상위권과 각 정책의 대표를 전체 6개 조건에서 재평가했다. 기존 결과와 겹치지 않는 복합 조건 10개에 넣기 전에 최대 350, 저속 300, 안쪽 +265, 55ms 안정, 12ms마다 +12, 중간 0, 바깥 −399를 고정했다. 해당 설정은 훈련 6/6과 독립 5/10을 기록했다. 독립 결과를 보고 온보드 설정을 재조정하지 않았다. 최적값을 실제 차량에서 확인하려면 직선에서 최고 출력에 도달하는지와 연속 S·상단 U턴에서 BC300/399 대비 완주율이 개선되는지 검증해야 한다. 시뮬레이션 시간은 실차 랩타임으로 환산할 수 없다. [훈련 및 독립 조건](manifest.json) · [최종 후보 파라미터](field_parameters.json) · [가변 속도 고정값](frozen_adaptive.json) · [357개 탐색 실행](search_runs.csv) · [선택 결과](training_scores.csv)

## 펌웨어와 테스트

- 고정 IR 35종 × 6모드에서 245,910개 1ms 샘플의 요청 PWM, 4채널 적용 PWM, 결승 호출을 참조와 비교했다. MAP-U는 코스 단계·하위 단계·적용 동작·폴백 원인도 대조했다. 차이 0건, 실제 반전 4,416건 중 10ms 조건 위반 0건이었다. SAFE05와 BC300·TREND·MAP-U의 참조는 32번 고정 후보, BC399는 29번 B+C, ADAPTIVE는 고정값을 준 탐색용 C 인스턴스다. [PWM 대조](pwm_parity.csv) · [32번 원본 파라미터](../sim32/frozen_selection.json)
- 각 모드에서 두 직접 PWM 입력을 재생했다. 실제 반전 2,088건에서 최단 연속 무출력 10ms, 위반 0건이다. 반대 요청 취소 시 기존 방향은 무출력 대기를 추가하지 않는지도 검사했다. 폐쇄 루프 100회에서 관측한 실제 반전 14,200건도 위반 0건이었다. 여기서 보호 시간은 기존 코드의 HAL tick 단위 조건이며 실제 드라이버 전기 사양은 미확인이다. [직접 반전 시험](direct_safety.csv)
- 결승 117건, 패널 체크포인트 54건, ADAPTIVE 구성 동작을 검증했다. 22는 짧은 검정과 코너 중 긴 검정에 조기 호출했다. 28은 이 둘을 걸러도 직선형 오인식에 호출했다. COURSE는 상단 오인식 예시를 걸렀고, 코스가 아직 출발 상태인 조건에서는 정상 모양의 검정에서도 호출을 보류했다. 기본 결승은 22다. [결승 테스트](finish.csv) · [패널 테스트](panel.csv) · [검증 메타데이터](verification.json)
- STM32F103ZE Cortex-M3용 두 이미지 모두 21개 컴파일 단위, 오류와 경고 0건으로 링크하고 Intel HEX를 만들었다. PC의 재생 모드들은 해당 C 루프를 Mock HAL에 연결한다. OLED·실차 모터·USB 업로드는 실기로 확인해야 한다. [통합판 로그](build-field.log) · [SAFE05 로그](build-safe05.log) · [로컬 HEX 경로와 SHA-256](hex_manifest.json)

## 파일과 재현

- [비교 HTML](report.html) · [완주율과 시간](holdout.svg) · [경로 그래프](comparison.svg) · [대표 PWM/IR trace](traces/) · [구간 속도](segment_speeds.csv)
- [통합 소스](../../Src/main.c) · [SAFE05 전체 main.c](../../variants/safe05/main.c) · [가변 속도 C](../../Inc/adaptive33.h) · [자동 탐색 코드](../../simulator/optimize33.py)
- [버튼과 3시간 시험 계획](../../docs/branch33-field-guide.md) · [27번 엔코더 검토](../../docs/branch33-encoder.md)

아래 명령은 `Core`에서 실행한다. 추적 결과와 함께 쓰려면 `--output results/sim33`를 넘긴다. 검증 스크립트의 기본 출력 폴더는 `results/sim33`이고, 탐색의 기본 출력 폴더는 `tests/out/sim33/results`다.

```powershell
$sourceCommit = '6c58f08edb9ea9df40eb42f58c76821b58fc4995'
python -X utf8 simulator/optimize33.py --commit $sourceCommit
python -X utf8 simulator/verify33.py --commit $sourceCommit
python -X utf8 simulator/verify.py --report results/sim33
python -X utf8 tests/build_firmware.py --toolchain '<CubeIDE ARM tools/bin>' --commit $sourceCommit --label firmware33
python -X utf8 tests/build_firmware.py --toolchain '<CubeIDE ARM tools/bin>' --commit $sourceCommit --label firmware33-safe05 --safe05
```

빌더는 상위 `LED_test`의 STM32 HAL/CMSIS, 링커 스크립트, 조교 RaceTimer 정적 라이브러리를 사용한다. HTML과 그래프의 링크는 저장소 내부 상대 경로이며, 로컬에서 HTML을 열면 재생을 볼 수 있다.
