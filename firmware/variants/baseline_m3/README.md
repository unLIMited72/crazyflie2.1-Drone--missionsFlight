# baseline_v2 기반 M3 패드 관측·센서 보정 후보

2026-11-17. 기존 `baseline/`은 수정하지 않았다. 이 디렉터리는 별도 실험 후보 **m3_candidate**이며 baseline_v2를 대체하거나 비행 검증 완료를 의미하지 않는다.

## 제공 내용

- `firmware/`: STM32 소스와 PC/ROS용 공유 cflib 관측 API.
- `artifacts/m3_candidate/cf2.bin`: Crazyflie 2.1 STM32 플래시 파일. ELF, 설정, 해시, v2 대비 패치, 변경 소스도 함께 보관.
- `reference/baseline_v2/`: 원래 v2 빌드 보존본.
- `docs/evidence/`: 빌드·실행 검증 결과.

M3를 시작하지 않은 M1/M2는 기존 ToF 급감 감지/보류/복귀와 기존 Flow 계산을 그대로 사용한다. M3에서는 26cm 높이, 30×30cm 수평 패드의 상대 위치와 로버 세계좌표 속도를 CrazyRadio AppChannel로 받는다. 기존 `vx, vy, yaw_rate, height` 명령과 기존 텔레메트리 A~H 형식을 변경하지 않는다. 기존 cflib 연결 객체를 공유한다.

M3 관측이 사라지거나 종료돼도 패드 노출 상태라면 지면 모델로 즉시 돌아가지 않는다. `EXIT`와 `LOCKED`의 의미를 반드시 아래 문서에서 확인한다. 이 후보는 자동 착륙기, 카메라 검출기, 접지 감지기 또는 모터 정지 제어기가 아니다.

## 문서

- [센서 모델·근거·제약](docs/DESIGN.md)
- [패킷 규격과 상태](docs/PROTOCOL.md)
- [PC/ROS 공유 연결 통합](docs/PC_ROS_INTEGRATION.md)
- [정지 로버부터 확인하는 시험 절차](docs/STATIONARY_ROVER_TEST_PLAN.md)
- [검증 결과·빌드·플래시·복귀](docs/BUILD_VALIDATION.md)

## 오프라인 재검사

```bash
cd $WORKSPACE/crazyflie_firmware
python3 baseline_m3/verify.py
# 필요할 때 ARM 재빌드도 수행
python3 baseline_m3/verify.py --build
```

무선 전송이나 ARM, 모터 작동, 플래시는 자동 실행하지 않는다. 플래시 명령과 초기 시험 조건은 BUILD_VALIDATION 및 시험 절차를 따른다.
