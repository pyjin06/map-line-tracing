# 29 · 월요일 고속 Line Tracing

22번 보라를 기준으로 A, B, B+C, B+D2, B+D4, B+D6를 한 펌웨어에서 선택한다. 기본값은 **B / 전진 상한 399 / 급회전 감속 끔 / 22번 결승 판정**이다. 기준 05·22·28번은 각각 기존 브랜치에 있다.

- [월요일 실차 시험과 버튼 조작](docs/monday-field-guide.md)
- [기준 브랜치 분석, 검증 결과와 한계](docs/monday-results.md)
- [결합 후보 PC 결과](results/monday/combined/report.html) · [실제 통합 코드 PC 결과](results/monday/integrated/report.html)
- [실험 데이터 목록](results/monday/README.md) · [펌웨어 빌드 기록](results/monday/build.log)

## 재현

`Core`에서 실행한다. PC C 컴파일러와 Python/Git을 사용한다. 실제 통합 소스는 현재 체크아웃에서 읽거나 `--commit`으로 특정 커밋을 지정한다.

```powershell
python tests/high_speed.py --combined
python tests/integrated.py
```

현재 CubeIDE 프로젝트의 `Drivers`, 링커 스크립트, 조교가 제공한 `Lib/librace_timer.a`를 사용해 빌드한다. CubeIDE의 GNU Arm 도구가 PATH에 없으면 `--toolchain`에 해당 `bin` 디렉터리를 지정한다.

```powershell
python tests/build_firmware.py --toolchain "<CubeIDE ARM tools bin>"
```

재생 결과와 로컬 HEX는 `tests/out/`에 생성된다. 릴리스 분석에는 모의 센서 입력과 실제로 기록된 모의 PWM을 사용한다. 월요일 실차에서 확인할 목표는 반복 완주와 8초 이내 기록이다.
