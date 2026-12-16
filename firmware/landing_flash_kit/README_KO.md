# A 펌웨어 설치·플래시 패키지

이 패키지는 **baseline_v2 기반 A 로그 감추력 펌웨어(landing_a_log, profile1)**입니다.
대상은 Crazyflie 2.1 STM32 + Flow deck v2입니다. 프로젝트 전체나 기존 PC 경로 없이 다른 PC에서 압축을 풀고 사용할 수 있습니다.

**ZIP 자체를 cfloader에 넣지 마세요.** 먼저 압축을 풀고 아래 스크립트를 실행합니다. 실제 플래시 파일은 `firmware/cf2.bin`입니다. B 펌웨어와 원래 baseline_v2 BIN은 포함하지 않습니다.

## 기능과 주의할 차이

새 착륙 트리거를 받으면 진입 직전 공통 추력 명령의50%로 낮춘 뒤500ms 동안 로그 형태로0까지 줄입니다. 자세 PID의 차동 보정은 계속 계산합니다. PWM50% 또는 실제 추력50%를 보장하는 의미는 아닙니다. 마지막 제동을 하는 B 모드도 아닙니다.

기존 제어 패킷, telemetry A~H와 ToF guard는 유지했고 진단 land 로그20개를 추가했습니다. 완료 또는 오류 정지 후에는 출력0/disarm/latch를 유지하며 **바닥에서 전원 재부팅 전까지 재점화하지 않습니다.**

**플래시만으로 감추력 동작이 시작되지는 않습니다.** 기존 PC/ROS에 트리거를 연결해야 합니다. `docs/TRIGGER_A_KO.md`를 확인하세요. firmware는 빌드·오프라인 검사된 실험 후보이며 이번 패키지 작업에서 실제 플래시·모터 작동·비행을 수행하지 않았습니다.

## 준비물

- Crazyflie 2.1, 배터리, Crazyradio PA 또는 Crazyradio 2.0.
- Python3.10 이상. 확인 환경은 Linux/Python3.10/cflib0.1.34입니다. 새 PC에는 Python3.10 또는3.11을 권장합니다.
- 최초 Python 의존성 설치용 인터넷. Python 자체, USB 드라이버와 offline wheel은 ZIP에 포함하지 않습니다.
- 프로펠러를 제거하고 cfclient/ROS/수신기 등 Crazyradio를 사용하는 다른 프로그램을 종료합니다.

ARM 컴파일러와 ROS는 플래시에 필요하지 않습니다. 가상환경은 대상 PC에서 새로 생성하세요.

## Ubuntu/Linux 설치

압축을 푼 `landing_a_log_flash_kit` 폴더에서 터미널을 엽니다.

```bash
# 필요한 시스템 도구가 없을 때 한 번 설치
sudo apt update
sudo apt install python3 python3-venv python3-pip libusb-1.0-0

# Python 버전 확인: 3.10 이상
python3 --version
python3 setup_tools.py
.venv/bin/python flash_landing_a.py --check
```

setup은 이 폴더 안에 `.venv`를 만들고 cflib0.1.34를 설치합니다. 기존 비행/ROS 가상환경을 변경하지 않으며 USB에도 연결하지 않습니다.

Crazyradio 권한 오류가 나면 [Bitcraze USB 권한 안내](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/usb_permissions/)를 따르세요. Ubuntu의 Crazyradio 권한 설정 예:

```bash
sudo groupadd -f plugdev
sudo usermod -aG plugdev "$USER"
printf '%s\n' 'SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="7777", MODE="0664", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/99-crazyradio.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

그룹 변경 후 로그아웃/로그인하고 Crazyradio를 다시 연결합니다. 플래시 스크립트가 권한 설정을 자동 변경하지는 않습니다.

## Windows PowerShell 설치

Python3.10/3.11 및 [Bitcraze Windows/Zadig 드라이버](https://www.bitcraze.io/documentation/repository/crazyflie-lib-python/master/installation/install/)를 설치하세요. Zadig에서 대상 Crazyradio 장치를 정확하게 선택합니다.

압축 해제 폴더에서:

```powershell
py -3.11 setup_tools.py
.\.venv\Scripts\python.exe flash_landing_a.py --check
```

Python3.10이면 첫 명령은 `py -3.10 setup_tools.py`입니다. Activate.ps1 실행은 필요하지 않습니다. Windows 실기체 플래시는 이번 작업에서 시험하지 않았습니다.

## A 펌웨어 플래시

1. Crazyradio는 PC USB에 연결합니다. 부트로더로 켤 대상은 **Crazyradio가 아니라 Crazyflie 기체**입니다.
2. 기체 전원을 끈 상태에서 기체 전원 버튼을 약3초 눌러 부트로더 모드로 진입하고 파란 LED 점멸을 확인합니다. 주변에서 부트로더 모드인 기체는 대상 한 대만 둡니다.
3. 아래 명령을 실행합니다. 검색 실패 시 명령 재실행 직후 검색 시간 안에 기체를 부트로더로 켜보세요.

Linux:

```bash
.venv/bin/python flash_landing_a.py --flash
```

Windows:

```powershell
.\.venv\Scripts\python.exe flash_landing_a.py --flash
```

완료 전 배터리/Crazyradio를 분리하지 마세요. 스크립트는 포함된 BIN의 크기/해시를 확인하고 STM32 firmware만 선택합니다. nRF/deck firmware는 선택하지 않습니다. 완료 후 실제 기체 재부팅과 센서 인식을 확인합니다.

정상 실행 중인 기체의 URI를 알고 있다면 선택적으로 warm boot를 사용합니다. URI는 실제 기체 설정으로 바꾸세요.

```bash
.venv/bin/python flash_landing_a.py --flash --warm radio://0/80/2M/E7E7E7E7E7
```

Windows에서는 Python 실행 경로만 `.\.venv\Scripts\python.exe`로 바꿉니다. 부팅/통신이 안 되면 cold boot 방식을 사용하세요.

기존 cfloader가 이미 설치된 PC에서는 아래 명령도 가능합니다:

```bash
cfloader flash firmware/cf2.bin stm32-fw
```

본 setup은 cflib만 설치하므로 cfloader 명령 자체를 설치하지 않습니다. 제공 스크립트가 같은 Bootloader API를 직접 사용합니다.

## 플래시 후 확인

프로펠러 없는 상태에서 부팅/Flow deck/ToF/기존 telemetry를 확인합니다. A firmware capability의 profile은1입니다. 지상/disarmed START는 거부되는 것이 정상이며 flying flag를 강제로 켜는 도구는 제공하지 않습니다. 기존 비행 경로에 연결하기 전 트리거 없는 일반 비행 및 ToF guard 회귀부터 확인하세요.

A는 단조 감추력이므로500ms 끝에 부드럽게 제동하는 기능이 아닙니다. 저추력에서는 자세 제어 여유가 작고0에서는 자세 제어가 불가능합니다. 출력 curve 완료와 패드 접촉 성공도 다릅니다.

## 문제 해결

- `Image is not ...`: 손상되거나 다른 BIN입니다. 검사를 우회하지 말고 원본 ZIP을 다시 복사합니다.
- USB/backend/access 오류: Linux libusb/udev 또는 Windows 드라이버를 확인합니다.
- bootloader 연결 실패: 다른 radio 프로그램 종료, 충전 상태, 부트로더 진입을 확인합니다.
- 중간 실패: 정상 firmware 상태로 가정하지 말고 cold boot로 다시 기록합니다.
- 다른 profile/기능 미지원: 올바른 A firmware인지 확인합니다. host raw 감소로 자동 fallback하지 않습니다.
- 완료 후 arm 불가: 의도한 latch입니다. 기체를 바닥에 두고 모터0 확인 후 전원을 재부팅합니다.

## 파일과 해시

- `firmware/cf2.bin`: A 원본 바이너리,318,384 bytes.
- `firmware/cf2.elf`, `cf2.map`: 디버깅용. 일반 플래시는 BIN만 필요합니다.
- `firmware/manifest.json`, `build.config`: 기존 빌드 기록/설정. 공통 manifest의 B 관련 메타데이터는 이 A 동작에 적용되지 않습니다.
- `flash_landing_a.py`, `setup_tools.py`, `requirements.txt`: 설치/플래시 도구.
- `host/`: 기존 연결을 공유하는 SDK와 A 전용 통합 예제.
- `shared/`: baseline_v2 대비 변경 소스/patch/라이선스 기록. 공통 A/B 소스이며 전체 재빌드 소스나 B 바이너리는 아닙니다.
- `SHA256SUMS`: 이 패키지 파일들의 해시.

A BIN SHA256:

```
2e167da8da1b1caaf6a3df9d7eb07ae4f12d7150e916ab85a1095fa2fae7fb40
```

이 BIN은 기존 A 빌드와 동일하며 이번 포장 과정에서 재컴파일/변경하지 않았습니다. 기존 baseline_v2로 복귀하려면 별도로 보존한 원래 baseline_v2 BIN을 사용해야 합니다.
