# 37번 검증 결과

기준은 36번 `d8b31168112e2960c5efc109850d02a65ddc90c3`이다. 일반 주행은 35번 C의 조향과 RaceTimer 조건을 사용하고, 계측에서만 명시적인 현장 버튼 조작으로 별도 PWM을 적용한다. UART 명령으로는 차량을 움직일 수 없다. [현장 사용법](../../docs/branch37-field-telemetry.md)

## 25·26번 타임아웃 분석

| 확인한 코드 | 재연결에서 취약했던 부분 |
| --- | --- |
| 26 초기 `451c5eb` 수신기 | 포트 오픈 직후 `d`를 한 번만 보내고 5초 `ReadLine`에서 대기했다. 포트가 열려도 보드 응답 여부, 보드 리셋, 완료된 로그 존재 여부를 구별할 핸드셰이크가 없었다. |
| 26 후속 `b70451e`, `e4ad8a6`, `9c14942` | 후속판은 재시도와 `ReadExisting`으로 바뀌었다. 자동 연결은 `pnputil` 출력의 CH340 표시명에 의존했다. 초기 자동 모드에는 파라미터 초기화 중 빈 `$PSScriptRoot`에서 `Join-Path`가 실패할 수 있는 구현도 있었다. 마지막 수정에서 이 기본 경로를 본문으로 옮겼다. |
| 26 펌웨어 | 정차 중 `HAL_UART_Receive(..., 0)`와 문자열·블로킹 전송을 사용했다. 명시적인 UART 수신 오류 재동기화가 없었고, `d` 요청은 내보내기 위치를 처음으로 돌렸다. 수신기는 `# END`를 검사했지만 CRC와 구간별 위치 정보가 없었다. |

사용했던 당시 차량에서 하나의 원인을 직접 확인할 기록은 없다. USB 분리 시 MCU도 리셋됐다면 RAM 로그가 사라지고, COM 포트가 다른 프로그램에 잡혀 있으면 `d`가 보드에 도달하지 않는다. 두 상태를 37번 초기 연결 절차와 부팅 응답으로 확인할 수 있다. [26번 수신 스크립트](https://github.com/pyjin06/map-line-tracing/blob/pyj-exp/26-purple-trace/tools/Save-RunTrace.ps1) · [26번 STM32 루프](https://github.com/pyjin06/map-line-tracing/blob/pyj-exp/26-purple-trace/Src/main.c)

## 빌드 및 검증

- STM32F103ZE Release 전체 빌드에서 22개 번역 단위를 컴파일했고 경고는 0건이었다. Intel HEX 레코드 체크섬과 플래시 벡터를 확인했다. 기존 35번·34번·SAFE05의 로컬 HEX는 기록된 SHA-256과 일치했다. [빌드 로그](build.log) · [HEX 경로·해시](hex_manifest.json)
- RAM 65,536바이트 중 로그 두 배열은 53,280바이트다. 링크 결과의 `.bss`는 55,772바이트, `.data`는 12바이트이고 리셋 순번용 `.noinit`는 8바이트다. 링커의 기본 힙 512바이트와 스택 1,024바이트 및 정렬을 포함해 8,200바이트가 남았다. 실제 스택 최고 사용량은 실측하지 않았다.
- 35/37 C 루프를 10개 모드와 3개 결승 설정에서 재생한 1,284,030표본의 요청·적용 PWM, 결승·패널 출력이 일치했다. 호스트에서 관측된 실제 극성 전환 20,296건은 최소 10ms 연속 무출력, 위반 0건이었다.
- C 시리얼 모의 시험에서 불완전한 명령 뒤 FE/NE/ORE 복구, 같은 구간 재요청, 가상 리셋, 버퍼 초과와 끝 이벤트 보존을 확인했다. C에서 생성한 프레임을 Windows PowerShell 수신기에 주입해 손상된 응답 건너뛰기, 분할 읽기, 핸들 교체 후 오프셋 재개, CSV 값과 경로의 중복 방지를 확인했다.
- 계측 다섯 프로파일의 PWM과 자동 마감, KEY 수동 중단, RaceTimer 결승 호출이 없음을 호스트에서 확인했다. 실차 USB 분리 시 전원 유지, 실제 CH340 열거와 프레이밍 오류 복구, DWT 최대값 및 물리 차량의 시험 정지 거리는 현장에서 확인해야 한다. [검증 수치](verification.json)

## 재현

```powershell
python -X utf8 simulator/verify37.py
python -X utf8 tests/build_firmware.py --toolchain '<CubeIDE ARM 도구의 bin 폴더>' --commit fcab13af786c3ab326ee6d14a5a649e5f923d13d --label firmware37
```

검증 스크립트는 모의 UART, 모의 버튼, 가상 1ms 시간을 사용한다. 실제 차량 데이터는 저장소에 포함하지 않았다.
