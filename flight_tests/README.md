# cflib 단독 비행·ToF 시험 스크립트

ROS 없이 [cflib](https://github.com/bitcraze/crazyflie-lib-python)만으로 기체 기본 동작과 Flow deck ToF 반응을 확인하는 초기 시험 스크립트입니다.

> ⚠️ 모든 스크립트는 **실제로 이륙·비행합니다.** 안전망 안에서, 주변 2 m 이상 비워 두고 실행하세요.
> 기본 URI는 `radio://0/80/2M` 입니다. 기체 주소가 다르면 각 파일 상단의 `URI`를 수정하세요.

```bash
pip install -r requirements.txt
python3 flight_test.py
```

| 스크립트 | 동작 |
|---|---|
| `flight_test.py` | 1.3 m 이륙 → 호버 → 전방 1.5 m 이동 → 착륙 |
| `flight_dof_test.py` | 1.3 m에서 전·후·좌·우 0.3 m 이동, yaw 45° 회전 (자유도 확인) |
| `tof_firm_test.py` | 1.0 m 이륙 → 5 s 호버 → 전방 1 m → 착륙 (ToF 펌웨어 확인용) |
| `tof_test.py` | 0.6 m 호버에서 **baseline → 보드 위 → 복귀** 3구간 동안 ToF·상태를 20 Hz로 CSV 기록 (MotionCommander) |
| `tof_vz_test.py` | 같은 보드 시험을 hover/velocity setpoint 직접 송신(20 Hz) + 자체 착륙 시퀀스로 수행, CSV 기록 |

`sample_results/`에는 실제 측정 CSV 3개(`tof_board_*.csv`, `tof_vz_hover_*.csv`, `a4_box_26cm_test.csv`)가 들어 있습니다.
CSV는 실행 디렉터리의 `results/`에 저장됩니다.
