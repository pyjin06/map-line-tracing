# 라인트레이싱 제출용 펌웨어

57번 모드 8을 고정했다. 강한 회전의 안쪽 PWM은 -300이다. 같은 방향의 강한 입력이 4ms 이상 유지된 뒤 넓은 패턴을 감지하면 안쪽 +270을 최대 16ms 요청한다. 직선 최대 PWM은 399다.

- [LMS 코드 제출용 STM32CubeIDE 프로젝트 ZIP](submission/LED_test-mode8-project.zip)
- [STM32 업로드용 HEX](submission/LED_test.hex)
- [펌웨어 진입점](Src/main.c)

KEY1로 출발한다. KEY3을 짧게 누르면 모드 표시와 종료 진단을 전환한다. 기존 1111 결승 판정과 상단 U턴 보호, 10ms 모터 반전 보호를 적용한다.

## 44번 BC399 실차 기록

새 차량에서 **보라색 BC399 원본으로 최초 완주**했다. 이후 **청록색 상단 U턴 개선판**은 이번 비교에서 약 **0.1초**를 단축해 **9.0초대**를 기록했다. 기록 차이는 반복 검증 전이다.

당시 펌웨어에서 대기 중 **KEY2**로 보라색·청록색을 전환하고 **KEY1**로 출발한다. [44번 BC399 실차 시험 보고서](docs/bc399-field-report.md)

## 보존한 32번 조향 탐색

31번의 사진 마스크와 차체 모델을 유지해 B+C PWM, 다단계 조향, 코스 추정 및 05 반전 보호를 비교한다.

- [후보와 독립 검증 결과](results/sim32/README.md)
- [재생 리포트](results/sim32/report.html) · [Pareto](results/sim32/pareto.svg) · [전체 데이터](results/sim32)
- [C 구현, 모형 한계와 실차 시험 순서](simulator/README32.md)

## 보존한 31번 폐쇄 루프 시뮬레이터

31번은 제공받은 트랙 마스크 위에서 실제 05·22·29·30번 C 제어를 비교한다. STM32 실차 코드는 30번 그대로다.

- [시뮬레이터 실행·차량 모델·영상 대조](simulator/README.md)
- [315회 결과 요약과 자료 목록](results/sim31/README.md)
- [재생 리포트](results/sim31/report.html) · [실험 설정](results/sim31/manifest.json)
- [제공된 트랙 원본과 추출 설명](track_model/README.md)

## 보존한 30번 실차 펌웨어

29번 B를 기본 조향으로 쓰고, 반시계 트랙의 두 안쪽 우회전 U턴에만 구간 조향을 시험한다. 부팅하면 **BASE / 프로필 2 / 22번 결승**이다. 코스 추정은 센서 근거가 이어지면 전진하고, 신뢰할 수 없으면 29번 B 요청으로 돌아간다.

- [트랙 구조, 전이도와 기존 브랜치 비교](docs/course-30.md)
- [월요일 실차 가이드와 버튼](docs/course-30-field-guide.md)
- [30번 결과와 재현 방법](results/course/README.md) · [상태 및 PWM 비교 리포트](results/course/report.html)

## 보존한 29번 비교 자료

29번 펌웨어에서 A, B, B+C, B+D2, B+D4, B+D6를 선택한다. 기본은 **B / 전진 상한 399 / 급회전 감속 끔 / 22번 결승 판정**이다. 29번은 원래 브랜치에서 사용할 수 있다.

- [월요일 실차 시험과 버튼 조작](docs/monday-field-guide.md)
- [기준 브랜치 분석, 검증 결과와 한계](docs/monday-results.md)
- [결합 후보 PC 결과](results/monday/combined/report.html) · [실제 통합 코드 PC 결과](results/monday/integrated/report.html)
- [실험 데이터 목록](results/monday/README.md) · [펌웨어 빌드 기록](results/monday/build.log)

## 재현

`Core`에서 실행한다. PC C 컴파일러와 Python/Git을 사용한다. 실제 통합 소스는 현재 체크아웃에서 읽거나 `--commit`으로 특정 커밋을 지정한다.

```powershell
python tests/high_speed.py --combined
python tests/integrated.py --commit 186c98724643eaa2ba54e6e96419d62c69db219c
```

현재 CubeIDE 프로젝트의 `Drivers`, 링커 스크립트, 조교가 제공한 `Lib/librace_timer.a`를 사용해 빌드한다. CubeIDE의 GNU Arm 도구가 PATH에 없으면 `--toolchain`에 해당 `bin` 디렉터리를 지정한다.

```powershell
python tests/build_firmware.py --commit 186c98724643eaa2ba54e6e96419d62c69db219c --toolchain "<CubeIDE ARM tools bin>"
```

재생 결과와 로컬 HEX는 `tests/out/`에 생성된다. 릴리스 분석에는 모의 센서 입력과 실제로 기록된 모의 PWM을 사용한다. 월요일 실차에서 확인할 목표는 반복 완주와 8초 이내 기록이다.
