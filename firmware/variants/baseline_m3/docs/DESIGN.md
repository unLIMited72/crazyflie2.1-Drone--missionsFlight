# M3 센서 보정 설계

## 문제와 모델

지면에 대한 세계 고도를 Z, 패드 상면의 세계 높이를 H, 기체 원점 기준 센서 높이를 s_z, 자세 회전행렬을 R이라 한다. 기존 바닥 ToF/Flow는 바닥이 z=0이고 움직이지 않는다고 가정한다. 26cm 패드가 들어오면 실제 센서 거리는 줄지만 기체 세계 Z는 그대로다. 움직이는 패드에서는 Flow가 보는 속도도 기체의 절대 속도가 아니라 패드에 대한 상대 속도다.

M3의 ToF 예측은 `(Z + s_z Rzz - H) / c`이다. `c = cos(max(0, tilt - 7.5deg))`로 v2의 ToF 원뿔 근사를 유지한다. 패드 높이 불확실성을 ToF 측정 잡음에 합친다. 이전 값을 반복해서 EKF에 넣지 않는다. 표면이 불확실하면 해당 측정 업데이트를 건너뛴다. 예측과 다른 센서 업데이트는 계속 진행하므로 무한 시간 고도 유지가 보장되지는 않는다.

Flow의 높이 분모는 `Z + s_z Rzz - H`, 몸체좌표 속도는 `v_drone_body - R^T v_rover_world`로 바뀐다. 기존 자이로 회전 보정과 센서 레버암은 유지한다. 로버 속도/패드 높이 불확실성을 측정 잡음에 추가한다. X/Y 두 혁신값이 모두 4σ 범위인지 먼저 확인한 다음 scalar update를 수행한다. 두 번째 residual은 첫 번째 update의 상태 변화까지 반영한다.

예: 세계 Z=0.51m, H=0.26m, 센서 오프셋 0인 시험에서 Flow 높이는 0.25m다. 기체와 로버가 같은 세계 속도 0.5m/s이면 Flow가 0이어도 기체 속도를 0으로 당기지 않는다. 이 두 사례를 실제 Kalman C 코드로 검사했다.

## 표면 판정과 전환

카메라 입력은 `패드 중심 - 기체 원점` 벡터를 **EKF 세계좌표 축**으로 표현한다. 패드 세계 yaw로 패드 직사각형 축에 투영한다. 단순히 패드 중심 위라는 이유만으로 보정하지 않고 센서 관측 영역이 패드 내부에 들어오는지 검사한다.

- ToF 반각 13.5°, Flow 반각 21°의 보수적인 원형 영역.
- 기체 기울기와 패드 기울기를 반경에 포함.
- 여유폭 = 설정 여유폭(기본 2cm) + 위치 3σ + 관측 나이와 상대 속도에 따른 이동 여유.
- ToF와 Flow의 전체 영역 포함 여부를 각각 판정. 경계에서 지면·패드가 섞이면 업데이트 보류.
- 패드 ToF는 연속 3개 정상 신규 측정으로 확인 후 사용.
- Flow는 패드 ToF 확인, 최근 100ms 이내 ToF 사용, 유효 Flow 품질, 패드 이격 12cm 이상 조건을 모두 요구.
- 원래 ToF/Flow 원시 로그를 고치지 않는다. 보정 여부는 별도 M3_STATUS에서 확인한다.

30cm 패드의 중심, 수평 자세, 위치 σ=5mm, 기본 여유폭 조건에서 25cm 이격은 Flow 반경 약9.6cm + 여유3.5cm로 들어갈 수 있다. 40cm 이격은 반경만 약15.4cm라 Flow 전체 포함이 불가능하다. 실제 입력 지연·기울기·위치 불확실성이 더해지면 사용 영역은 더 좁아진다. 따라서 패드에 접근하는 전 구간을 Flow로 처리한다고 가정하면 안 된다.

## Flow를 쓰기 어려운 구간

신규 카메라 상대 위치의 차분으로 `v_drone_world = v_rover_world - d(relative_position)/dt`의 XY 속도 관측을 만든다. 차분 간격 30~120ms, 비중복 관측 쌍을 사용하고 위치·로버 속도 불확실성을 반영한다. 최근 유효 패드 Flow가 있으면 이 관측을 생략하고, 카메라 속도 사용 후 50ms 동안 Flow를 생략한다. **카메라 위치를 세계 고도로 직접 융합하거나 고도를 명령하지 않는다.**

위치 차분은 노이즈에 민감하고 순간 로버 속도를 구간 평균의 근사로 사용한다. 일정한 낮은 속도의 직선 이동부터 시험해야 한다. 카메라와 IMU 자세 오차의 상관관계를 완전히 모델링한 상대 EKF는 아니다. 가속·회전·가림 상황을 보장하지 않는다.

## 활성화·유실·종료

M3는 SYNC/START로만 활성화된다. 초기 부팅과 정상 M1/M2에서는 관측 패킷만으로 활성화되지 않는다. 패드·로버 관측은 150ms freshness, 두 입력 시간차 50ms 이하를 요구하며 **새로운 쌍**이 완성돼야 commit 및 500ms lease 갱신을 한다. 부분 수신은 이전 정상 쌍을 freshness 한도 안에서 유지한다. invalid 입력은 해당 유효성을 즉시 해제한다. SYNC/QUERY/중복 입력은 lease를 늘리지 않는다.

패드 노출 가능성을 한번 인지하면 `risk`를 유지한다. 관측 유실, END, 큐 overflow가 발생해도 그 자리에서 패드를 바닥으로 해석하지 않는다. 패드 관측이 없거나 명확하게 영역 밖인 상황에서, 세계 지면 예측과 4cm 이내로 맞는 ToF 5개 및 Z 분산 <0.0025 조건이 충족되면 지면으로 복귀한다. 복귀 판단은 추정치에 의존하며 절대적인 지면 식별 센서가 아니다.

패드 노출 중 EKF reset은 높이 기준을 잃으므로 `LOCKED`를 유지한다. 이 구현에는 공중에서 LOCKED를 풀어주는 명령이 없다. 착지·모터 정지 후 바닥에서 재부팅하고 세계 높이 기준을 다시 설정한다. M3 종료 후 `BASE` 전에는 M1/M2로 복귀 완료로 취급하지 않는다.

## 지면 근접 및 적용 범위

- 패드 이격 12cm 미만에서는 Flow를 제외한다. PMW3901 사양의 약8cm 최소 거리보다 여유를 둔 **초기 실험 설정값**이다.
- ToF는 드라이버가 유효하다고 판정한 원본 측정만 받는다. M3 기하 계산은 센서-패드 높이 1.5cm 미만을 받지 않지만, 이것이 VL53L1X의 그 거리 정확도를 보증하는 것은 아니다.
- 기체 ≤약10° 기울기, 패드 ≤5°, 위치 σ≤3cm 조건. 패드가 기울어진 정밀 평면 모델은 구현하지 않았다.
- 로버 수평속도 성분 각각 ±2m/s는 **입력 표현 범위**다. 비행 인증 속도가 아니다. 수직속도 ±0.03m/s, yaw rate ±0.01rad/s까지만 허용하며 그보다 큰 회전/승강은 거부한다. H는 세션 동안 고정이다. 일정하지 않은 패드 높이는 지원하지 않는다.
- Flow 품질의 `motion==0xB0`, 읽기 성공, `squal>=10`은 M3에만 적용하는 실험 기준이다. 표면 재질·조명에 따른 조정이 필요하다.
- 센서 수평 위치 차이·장착 오차는 현재 여유폭으로 흡수하는 근사다. body 원점/센서 평면 s_z와 기존 flowdeckPos 파라미터를 일관되게 보정해야 한다.
- 실제 로버 본체 322×220×251mm의 옆면/상판/바퀴를 패드로 모델링하지 않는다. 30×30cm 패드 밖의 로버 구조물은 UNKNOWN 보류 영역이 될 수 있다.
- 최종 접지 판단, 모터 정지, 이탈 경로와 외부 제어기 abort는 별도다. 관측이 끊긴 채 무조건 height를 유지하거나 END로 강제 지면 전환하지 않는다.

## 수정 범위

추가 `m3_protocol.c`는 wire/session/freshness, `m3_bridge.c`는 AppChannel→고정 RTOS 큐, `m3_fusion.c`는 표면/센서 선택을 담당한다. estimator task만 M3 상태와 EKF를 수정한다. platform task는 최대 8개 큐에 nonblocking으로 넣는다. 한 estimator 반복에서 최대 4개를 처리하고 overflow drain도 최대 8개로 제한한다. 다운링크도 nonblocking이며 응답 최대100Hz, 주기 상태10Hz다. 실제 radio 부하/RTOS 스택/지연 측정은 남아 있다.

기존 PID/commander/supervisor/ToFguard/ddHealth/기존 host 및 A~H 정의는 v2와 동일하다. Flow 원래 함수와 log/param 선언은 파일 앞부분에 byte-for-byte 보존했고 별도 M3 함수를 추가했다. Flow 드라이버에는 M3용 timestamp/품질 메타데이터만 추가했다. M1/M2의 수치 경로 동일성은 합성 입력 S/P 비교로 검사했다. 펌웨어 추가 작업량으로 인한 실시간 스케줄 변화까지 동일하다는 뜻은 아니다.

## 자료와 설계 판단의 구분

1. [Bitcraze CRTP Platform/AppChannel](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_platform/): AppChannel 13:2, 최대30byte를 이용해 기존 Commander와 독립 전송.
2. [Bitcraze localization protocol](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/crtp/crtp_localization/): 기존 extpos는 기체 세계 위치에 대한 인터페이스다. 패드 상대 위치를 extpos로 그대로 보내지 않는다.
3. [Bitcraze Flow deck guide](https://www.bitcraze.io/documentation/tutorials/getting-started-with-flow-deck/): 평면 지면을 보는 Flow 운용 전제를 검토.
4. [ST VL53L1X datasheet](https://www.st.com/resource/en/datasheet/vl53l1x.pdf): 기본 FoV 27°를 근거로 전체 관측 영역 검사를 보수적으로 설정. 이는 센서 빔의 모든 재질별 반환을 예측하는 모델은 아니다.
5. [PixArt PMW3901MB datasheet, distributor copy](https://www.codico.com/en/mpattachment/file/download/id/952/): 약42° 관측각과 최소 동작 거리 참고. 12cm 차단, σ/innovation/lease 수치는 이번 구현의 실험 설계값이며 제조사 권장 착륙 정책이 아니다.

온라인 자료와 현재 vendored 펌웨어의 실제 ToF/Flow 측정식을 함께 확인했다. 논문의 이동 플랫폼 착륙 성공 사례를 이 기체의 성공 보장으로 사용하지 않았다.
