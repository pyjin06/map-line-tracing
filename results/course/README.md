# 30 · PC 결과와 초기 설정

| 모드 | 독립 비교 목적 |
| --- | --- |
| BASE | 29번 B·399 기준 |
| MAP-DIR | 두 U턴의 애매한 IR에만 우회전 힌트 |
| MAP-SPEED | 일반 코너와 U턴 상한, 구간 근거가 있을 때의 선제 감속 |
| UPPER-U | 상단에서만 ENTRY/TURN 상한, 애매한 IR 보정, REACQUIRE 감속 및 EXIT 복귀 |
| BOTH-U | 상단과 하단에 U턴 제어. 두 U턴의 상한은 별도 |
| MAP-COMBINED | MAP-SPEED와 두 U턴 제어를 결합 |

### 확인한 점

- 6개 모드의 13개 코스 입력과 기존 29번 B의 23개 입력을 검사했다. BASE의 PWM 요청·적용과 결승 호출은 기존 29번 B와 일치했다. 전체 정상 순서는 기본·짧은·긴 입력에서 동일했고, 지정한 단계 체크포인트는 모두 잡혔다.
- 정상 입력의 상단 U턴에서 인접 라인과 분리 패턴을 이어줬을 때 BASE는 의도 반대 요청 15ms, 반대 적용 6ms였다. MAP-DIR과 UPPER-U는 각각 2ms와 0ms였다. 반대 차이는 합성 입력에 붙인 방향과 PWM 부호를 비교한 값이다. 실제 차의 경로 측정값은 아니다.
- 오래 지속된 라인 상실, 상단 진입 누락, 잘못된 첫 방향, 정체에서는 SENSOR_ONLY로 전환했다. 추가 조향을 끈 뒤 29 B와 요청이 일치했다. 모든 주행 및 직접 PWM 비교에서 실제 부호 전환 전 10ms 무출력 위반은 0건이었다.
- 22 원본, 28 보호와 COURSE를 별도로 검사했다. 상단에서 중앙 뒤에 나오는 결승형 전검정에서 28 보호는 조기 호출했고 COURSE는 복귀까지 보류했다. 반대로 정상 복귀 단계가 추정되지 않는 별도 결승 입력에서는 COURSE가 결승을 통과시켰다. 실험용으로만 사용하는 이유다.

### 파일

[리포트](report.html) · [요약](summary.csv) · [전이](transitions.csv) · [PWM 반전](reversals.csv) · [결승](finish.csv) · [프로필](settings.csv) · [버튼](panel.csv) · [29번 회귀](legacy.csv) · [입력](inputs/) · [트레이스](traces/) · [SVG](graphs/) · [실행 커밋과 파라미터](manifest.json) · [STM32 로그](build.log)

### 재현

`Core`에서 `python tests/course.py`를 실행하면 체크아웃 소스를 MSVC 또는 GCC/Clang으로 재생하고 `tests/out/course/report.html`을 만든다. 29번 커밋과 저장된 29번 비교 CSV가 필요하다. [manifest](manifest.json)의 소스 커밋을 `--commit`으로 넣으면 같은 C 코드를 재생한다.

STM32는 CubeIDE 프로젝트 옆 `Drivers`, 링크 스크립트, TA `Lib/librace_timer.a`를 사용한다. 두 버전을 별도 경로로 만들 수 있다.

```powershell
python tests/build_firmware.py --toolchain "<CubeIDE ARM bin>" --commit 186c98724643eaa2ba54e6e96419d62c69db219c
python tests/build_firmware.py --toolchain "<CubeIDE ARM bin>" --commit "<manifest의 30번 소스 SHA>" --label firmware30
```

이 결과는 합성 IR에서 명령과 상태를 점검한 것이다. 실차 랩타임, 드라이버의 물리 사양, 코스 결승의 평가 허용 여부는 확인하지 못했다. [현장 안내](../../docs/course-30-field-guide.md)
