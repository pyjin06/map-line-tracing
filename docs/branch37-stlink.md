# ST-LINK로 37번 RAM 로그 읽기

1. 37번 펌웨어로 주행 또는 계측을 끝낸 뒤, **차량 보드 전원을 켜 둔다.** 전원이 끊기거나 새 주행을 시작하면 기존 RAM 로그를 잃을 수 있다.
2. 차량과 ST-LINK의 SWD를 연결하고 ST-LINK를 PC에 연결한다. CubeProgrammer GUI나 IDE 디버그 세션이 프로브를 사용 중이면 종료한다.
3. [Receive-STLinkTelemetry.cmd](../tools/Receive-STLinkTelemetry.cmd)를 더블클릭한다. **RAM 추출 중**에는 차량 전원과 연결을 유지한다. **CSV saved or already present**가 뜨면 끝이다. 기본 저장 폴더는 `LED_test\race-logs37`이다.

Windows의 STM32CubeProgrammer와 Python 3이 필요하다. Python 패키지 설치나 COM 포트 입력은 필요 없다. 로거가 CubeProgrammer CLI를 설치 경로에서 찾아 실행하며, 기존 `Core\tests\out\firmware37\LED_test.{hex,elf,map}` 세 파일을 사용한다. 이 폴더가 없는 다른 PC에는 원래 37번 빌드의 세 산출물을 복사한다. 여러 프로브를 연결한 경우 한 개만 남기거나 `Receive-STLinkTelemetry.cmd -ProbeSerial <시리얼>`로 지정할 수 있다. [37번 HEX 해시와 경로](../results/telemetry37/hex_manifest.json)

| 표시 | 조치 |
| --- | --- |
| ST-LINK 미연결 | PC에 ST-LINK를 연결한 뒤 다시 실행한다. |
| MCU 연결 또는 Hot Plug 읽기 실패 | 차량 전원, SWD 연결, 프로브를 사용하는 프로그램을 확인하고 다시 실행한다. |
| 펌웨어 불일치 | 실제 Flash 또는 로컬 ELF/HEX가 이번 37번 이미지와 다른 경우다. CSV는 저장되지 않는다. |
| 저장된 주행 없음 | 37번에서 주행을 끝낸 뒤 전원을 유지하고 다시 실행한다. |
| 주행 진행 중 | 완전히 멈춘 뒤 실행한다. |
| 불완전한 읽기, 주행 변경, 연결 중단 | CSV를 저장하지 않는다. 같은 주행 기록이 남아 있으면 재연결 후 CMD를 다시 실행한다. |
| CSV saved or already present | 표시된 파일을 열면 된다. 같은 주행을 먼저 UART로 받았다면 해당 CSV 경로가 다시 나온다. |

## 추출 방식

- ELF의 RAM 심볼 16개를 읽고 각 주소·크기를 MAP과 대조한다. 기존 HEX의 SHA-256을 검사한 뒤 ELF에서 얻은 27,504바이트의 Flash 이미지와도 대조한다.
- STM32CubeProgrammer CLI는 프로브 열거와 `port=SWD mode=HOTPLUG`의 메모리 읽기만 실행한다. Hot Plug는 대상 리셋이나 정지 없이 연결하는 모드다. 연결 실패 시 같은 로그는 케이블을 확인하고 다시 읽을 수 있다. [ST Hot Plug 설명](https://dev.st.com/stm32cube-docs/prog/2.24.0/en/docs/markup/STLink_Connection_page.html) · [ST CLI 메모리 읽기](https://dev.st.com/stm32cube-docs/prog/2.24.0/en/docs/markup/CubeProg_Command_Lines.html)
- Flash를 먼저 비교하고 완료 메타데이터를 확인한다. 추출한 두 RAM 스냅샷의 데이터와 메타데이터, 마지막 메타데이터와 Flash가 일치해야 저장한다. 엔코더와 PWM은 기존 24바이트 구조체에서 읽는다. 기록 개수, 바이트 길이, 마지막 정지 이벤트도 검사한다.
- UART와 SWD가 같은 CSV 저장 함수를 호출한다. 정기 표본 다음에 이벤트를 붙인 바이트열의 SHA-256과 장치·부팅·주행 ID를 기존 파일명에 그대로 쓴다. CSV 열과 순서는 유지했다. 예전의 `uptime_ms` 열은 추출 시각에 따라 달라지므로 신규 CSV에서는 공란이다. UART 창에는 연결 시 uptime이 계속 표시된다. 이미 저장한 CSV는 그대로 사용한다.

PC 모의 시험은 `python -X utf8 tests/verify_stlink_telemetry.py`로 재실행할 수 있다. 기존 C 제어 코드에서 나온 Trace37 레코드와 ELF 주소로 RAM을 구성해 UART와 SWD의 CSV 파일 내용과 이름을 비교한다. 이 작업의 기준과 변경 후 펌웨어 소스 및 35·37 HEX 해시는 일치했다. 설치된 CLI에서 프로브 미연결 상태를 확인했고, 실제 ST-LINK와 차량을 연결한 읽기는 시험하지 못했다. [모의 검증 결과](../results/telemetry37/stlink_verification.json)
