# AI-deck 1.1 / GAP8 / HM01B0 자동 노출 펌웨어

자동 노출 ON의 **실제 빌드된 펌웨어**와 JTAG 실행·플래시 스크립트다. 현재 기체에는 실행·플래시하지 않았다. 자동 노출 수렴·밝기 개선·스트리밍 FPS는 기체에서 확인해야 한다.

## 파일

| 파일 | 용도 | 크기 |
|---|---|---:|
| `images/aideck_gap8_160x160_ae.bin` | 자동 노출 ON, 외장 HyperFlash용 raw 이미지 | 58,400 bytes |
| `images/streamer_ae.elf` | 같은 펌웨어의 JTAG RAM 실행용 ELF | 1,122,120 bytes |
| `images/aideck_gap8_160x160_manual.bin` | 기존 수동 노출 설정으로 돌아갈 때 쓰는 이미지 | 57,376 bytes |
| `images/streamer_manual.elf` | 수동 노출 설정 ELF | 1,111,848 bytes |
| `SHA256SUMS` | 4개 바이너리 무결성 검사 | |
| `reports/auto_exposure.patch` | 원본 대비 변경 내용 | |
| `reports/verification.json` | 실제 수행한 오프라인 검사와 미수행 항목 | |

자동 노출 이미지 SHA256:

```text
2deaad51894d14308590989899bab7c79ed69d6fd2138857a40ff058dd4d456e
```

## 변경 범위와 출처

사용자가 기존 진단에서 지정했던 다음 소스를 읽기 전용 기준으로 복사했다.

```text
/home/lab/Crazyflie_HW_Development/NanoCockpit_QVGA_Baseline/baseline/gap8_160x160/nanocockpit
```

`source_ae/nanocockpit/examples/streamer/config.h`에서 다음 두 항목만 변경했다.

```c
#define HIMAX_AE (1)
#define HIMAX_CONFIG_DUMP_ONCE
```

첫 항목은 센서 AE_CTRL에 1을 기록한다. 두 번째 항목은 원래 코드에 있던 첫 프레임 획득 후 레지스터 읽기·로그 출력을 켠다. 카메라 드라이버 알고리즘을 새로 작성하거나 실시간 통신 명령을 추가하지 않았다.

유지한 설정:

- HM01B0 HALF, 센서 162×162, 사방 1px 크롭, 전송 160×160 Mono8.
- 센서 orientation 0x03, 외부 픽셀 클록 6MHz.
- 센서 프레임 타이밍 목표 60FPS. 실제 저장 FPS 보장은 아님.
- CPX 단방향 SPI 30MHz 및 NanoCockpit ESP32와의 프로토콜.
- 초기 노출 10ms, 초기 analog gain 2×, digital gain 1×. **AE ON에서는 센서가 이후 노출·gain을 바꿀 수 있으므로 고정값이 아니다.**

AE 목표·상한은 SDK Himax 초기화 설정을 유지했다. 확인한 SDK 소스의 AE_TARGET_MEAN은 0x3C, MAX_INTG는 0x0154다. 별도의 포화 방지 정책·노출 상한 튜닝·플리커 조정은 추가하지 않았다. AE를 켠다고 흰 체커보드의 포화나 모션 블러가 반드시 사라지는 것은 아니다.

`source_manual`은 원본 소스와 동일하다. 복구 이미지는 그 소스를 다시 빌드한 파일이며, 현재 기체 플래시를 읽어 만든 백업은 아니다. 원본 파일별 SHA256은 `reports/source_provenance.json`에 있다.

## 빌드와 검사 결과

Docker 접근이 제한된 작업 환경에서 서버의 설치된 GAP SDK 3.8 계열과 RISC-V 툴체인으로 컴파일·링크·이미지 패키징을 실제 수행했다.

- SDK commit: `092a315287a149cf2280f8f47470c44e511f2090` (3.8.0_dev 병합 계열).
- GCC: `riscv32-unknown-elf-gcc 7.1.1`.
- 런타임: GAP8_V2 / PULP OS, 기존 baseline과 같은 빌드 경로.
- AE 펌웨어 L2 사용량: 53,848 / 524,288 bytes (약 10.27%).
- ELF32 little-endian RISC-V, 진입 주소 0x1c000080 확인.
- ELF의 모든 file-backed LOAD 구간이 raw flash 이미지에 포함되는지 확인.
- 원본 소스 해시, AE 복사본의 변경 2항목, 수동 복사본 동일성 확인.
- shell 문법 검사 및 RAM/플래시/복구 명령 dry-run 통과.
- **하드웨어 RAM 실행, 센서 AE 레지스터 실제 읽기, flash 기록, 재부팅 시험은 아직 수행하지 않았다.**

로그는 `logs/`, 도구 버전과 검사 결과는 `reports/`에 보존했다. 미리 빌드된 바이너리를 적용할 때 재컴파일할 필요는 없다.

## 장비 연결

Linux 호스트에서 Crazyflie + AI-deck에 전원을 공급하고, Olimex ARM-USB-TINY-H를 **AI-deck의 GAP8 JTAG 커넥터**에 연결한다. ESP32 쪽 커넥터와 구분하고 핀 1 방향을 확인한다. 프로펠러를 분리하고 미션 제어 프로그램을 종료한 상태에서 작업한다.

이 절차는 현재 NanoCockpit ESP32 펌웨어를 그대로 사용하는 경우다. ESP32나 Crazyflie STM32 펌웨어는 변경하지 않는다. 사용자가 이전에 성공했던 `bitcraze/aideck:3.8.1` 컨테이너와 같은 Olimex 케이블 설정을 사용한다.

## 1. 파일 검사

일반 터미널에서:

```bash
cd /home/lab/NanoCockpit_Calibration/auto_calibration/firmware_ae_160x160_20261116
sha256sum -c SHA256SUMS
```

네 파일 모두 `OK`여야 한다. 기체에 쓰지 않고 명령만 확인하려면:

```bash
bash scripts/device.sh flash-ae --dry-run
```

## 2. 권장: 먼저 JTAG RAM 실행

```bash
bash scripts/device.sh run-ae
```

내부적으로 `sudo docker run ... bitcraze/aideck:3.8.1`을 사용한다. sudo 비밀번호는 사용자가 자신의 터미널에서 입력한다. 이미 Docker 그룹 권한이 있다면 다음처럼 실행할 수 있다.

```bash
DOCKER_SUDO=0 bash scripts/device.sh run-ae
```

이 작업은 **flash에 기록하지 않고** ELF를 GAP8 RAM에 올려 실행한다. 테스트 중에는 JTAG 연결과 이 터미널을 유지한다. 다른 터미널에서 기존 뷰어를 실행하여 영상을 확인한다.

예상 로그 형식(실측 결과가 아닌 확인할 패턴):

```text
HIMAX format:              2 (162 x 162px)
HIMAX exposure:            AE 1, INTG 10.00ms ...
Camera crop:              160 x 160px (TOP 1px, LEFT 1px, RIGHT 1px, BOTTOM 1px)
...
HIMAX current exposure:    AE 1, INTG ... AGAIN ... DGAIN ...
```

첫 `HIMAX exposure`는 초기 설정 출력이고, `HIMAX current exposure`는 첫 프레임 이후 실제 레지스터를 읽은 출력이다. 첫 프레임은 아직 AE가 수렴하지 않았을 수 있다. 로그 한 번만으로 AE 수렴·포화 개선을 판정하지 않는다.

뷰어 실행 예시:

```bash
cd /home/lab/NanoCockpit_Calibration/aideck-gap8-examples/nanocockpit/client/aideck_cpx_streamer
.venv/bin/python -m aideck_cpx_streamer.plt_viewer
```

실제로 이 프로젝트의 소스는 `aideck_cpx_streamer/plt_viewer.py`에 있다. 기존에 사용하던 뷰어 실행 명령이 있다면 그대로 사용해도 된다. PC는 `aideck-nanocockpit` Wi-Fi에 연결한다. Docker 이미지가 없어서 다운로드가 필요하면 기체 Wi-Fi로 바꾸기 전에 인터넷 연결에서 `sudo docker pull bitcraze/aideck:3.8.1`을 실행한다.

밝은 장면·어두운 장면을 번갈아 보여 주고, 잠시 정지해 밝기 변화와 흰 칸 포화, 노이즈, 움직일 때 블러를 관찰한다. 단순히 평균 밝기가 일정하다고 해서 기하 보정이 좋아졌다고 판단하지 않는다.

RAM 시험 종료는 JTAG 터미널에서 Ctrl-C다. 뒤이어 출력되는 OpenOCD 종료 메시지는 정상 종료 과정에서 생길 수 있다. 전원을 껐다 켜면 기존 flash 펌웨어가 다시 실행된다.

## 3. 자동 노출 펌웨어를 영구 적용

RAM 시험을 종료한 뒤:

```bash
cd /home/lab/NanoCockpit_Calibration/auto_calibration/firmware_ae_160x160_20261116
bash scripts/device.sh flash-ae
```

이 명령은 `images/aideck_gap8_160x160_ae.bin`을 외장 HyperFlash에 기록한다. **GAP8의 기존 부팅 이미지/bootloader 영역을 덮어쓰는 NanoCockpit 방식**이다. 현재 사용하는 NanoCockpit 구성에 맞춘 절차이며, `cfloader ... deck-bcAI:gap8-fw` OTA 명령과 혼용하지 않는다.

명령이 오류 없이 완료되면 전원을 끄고 JTAG를 분리한 뒤 전원을 다시 켠다. 기존 뷰어로 160×160 영상이 다시 나오는지 확인한다. 플래시 도구의 종료 성공만으로 영상 동작까지 검증된 것은 아니므로 재부팅 후 확인이 필요하다.

## 4. 기존 수동 노출 설정으로 복구

Olimex를 GAP8 JTAG에 다시 연결하고 전원을 공급한 뒤:

```bash
cd /home/lab/NanoCockpit_Calibration/auto_calibration/firmware_ae_160x160_20261116
bash scripts/device.sh restore-manual
```

AE OFF / 10ms / analog 2× / digital 1× / 160×160 baseline을 다시 기록한다. 완료 후 전원 OFF → JTAG 분리 → 전원 ON 순서로 확인한다. 이것은 기존 NanoCockpit 수동 노출 설정으로의 복귀이며 Bitcraze 일반 OTA bootloader 복원 절차는 아니다.

## 스크립트와 같은 raw flash 명령

래퍼 대신 직접 실행하려면 위 bundle 폴더에서:

```bash
sudo docker run --rm -it \
  -v "$PWD:/module:ro" -w /module \
  --device-cgroup-rule="c 189:* rmw" \
  -v /dev/bus:/dev/bus:ro \
  bitcraze/aideck:3.8.1 \
  bash -c 'source /gap_sdk/configs/ai_deck.sh; f=/module/images/aideck_gap8_160x160_ae.bin; gap8-openocd -c "gdb_port disabled; telnet_port disabled; tcl_port disabled" -c "script interface/ftdi/olimex-arm-usb-tiny-h.cfg; script target/gap8revb.tcl; script tcl/flash_image.tcl; script tcl/jtag_boot.tcl; gap_flash_raw_hyper $f $(stat -c %s $f) /gap_sdk/tools/gap8-openocd-tools; exit;"'
```

`device.sh`는 이와 동일한 플래시 방식을 사용하면서 SHA256 검사를 먼저 수행한다. `.elf`를 raw flash 이미지 대신 넘기면 안 된다.

## 다시 빌드

현재 서버의 SDK 경로가 유지되어 있으면:

```bash
bash scripts/build_local.sh
python3 scripts/check_bundle.py
```

이 명령은 bundle 내부의 build 산출물만 다시 생성한다. 원본 프로젝트나 장치에는 쓰지 않는다. `SDK_DEPS`로 다른 설치 경로를 지정할 수 있다.

공식 플래시 절차: https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/development/flashing/
공식 NanoCockpit 설정 설명: https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/examples/nanocockpit/streamer/
