# 영상 인지에 필요한 기체 상태

## 공통 변환과 데이터 의존성

PROPOSED: T_A_B 는 B 의 좌표를 A 로 옮긴다. `T_map_target=T_map_ekf T_ekf_body T_body_camera T_camera_target`. PnP 자체는 image corners, 실제 black code 크기, K,D 가 필요하고 기체 XYZ 나 ToF 를 직접 요구하지 않는다. PnP 결과를 body 로 옮길 때 extrinsic, world/map 으로 옮길 때 XYZ 와 Quaternion, map registration 이 필요하다. 이 구분 없이 모든 검출을 state invalid 로 버릴 필요는 없다.

```mermaid
flowchart LR
 Image --> Corners --> PnP[Relative camera pose]
 K[Intrinsics and black code size] --> PnP
 PnP --> Body[Body relative pose]
 Extrinsic --> Body
 Body --> World[Approximate world target]
 Snapshot[Completion-time XYZ and Quaternion] --> World
 Rate[Body rates velocity sensor trust] --> Quality[Observation qualification]
 World --> Quality --> Goal[Rate-limited goal correction]
```

FrameStateSnapshot 은 R2_03 의 completion contract 를 따른다. 검사 후 최신 state 로 교체하지 않는다. world target 은 capture-time 진실값이 아닌 수신상태 근사다. 각 입력의 block timestamp·age·skew 를 보존한다.

## 자세와 각속도

Quaternion 은 body→local world 회전, camera optical 은 +z 앞,+x 오른쪽,+y 아래다. 전방 body FLU 카메라의 예시 회전은 optical z→body x, optical x→body−y, optical y→body−z 이며 실제 장착 extrinsic 을 측정한다. Euler pitch 는 legacy 부호를 그대로 Quaternion 에서 구한 pitch 와 비교하지 않는다.

p/q/r=body X/Y/Z angular rate 이고 gyro deg/s 에π/180 을 곱한다. 각도와 각속도는 다르며 yaw rate 는 일반적으로 body r 와 완전히 동일하지 않다. 큰 roll/pitch 에서는 Euler rate 변환이 필요하다. p/q/r 은 회전 중 관측 거부·가중치 저하, 특징점 운동의 원인 구분, limited bearing stabilization 에 유용하다. capture 시점이 없으므로 ω×정확한 exposure interval 로 완전 motion compensation 한다고 주장하지 않는다.

camera lever arm r_BC 에 대해 `v_camera_world=v_body_world+R_world_body(ω_body×r_BC)`다. 가속도 보정에는 angular acceleration×r 와 ω×(ω×r) 항도 생기며 noisy gyro 미분과 촬영시각 부재 때문에 초기안은 보정량을 정밀 적용하기보다 관측 quality 제한에 사용한다.

## 미션별 최소 요구

| 계산 | 필수 | 보조/진단 | 거부·제한 조건 |
|---|---|---|---|
|M1 ID 검출|image,K/검출기 설정|frame ID/수신간격|가림·작은 code 는 pose 와 분리 |
|M1 PnP|K,D,실제 code side,corners|reprojection/크기/각도|PnP 급변·불가능 depth |
|M1 world 보정|XYZ,Quaternion,extrinsic,map 등록|velocity,p/q/r,Flow/EKF quality|stale state·급회전·큰 단일 보정 |
|Ring 크기/평면|K,D,opening prior/경계|attitude,p/q/r,XYZ|부분 개구부·모호한 plane |
|Pillar/Wall ground ray|K,D,attitude,extrinsic,camera 지면높이/ground plane|vz,range,Flow quality|지면 기준 불명확·ray 수평 근접 |
|Gate 정렬/통과|opening/normal,body pose/velocity,rotor bounds|p/q/r,ToF 와 ground health|swept clearance 미충족 |
|Rover world motion|드론 XYZ/velocity/Quaternion,상대 pose,marker→pad|p/q/r,Flow suitability,ToF surface|ego 오염·burst 차분·미확인 transform |

acc 와 stateEstimate.acc 는 수직 jump 와 동역학 일관성 진단에 쓰며 최소 PnP 입력은 아니다. EKF Z 와 range 를 독립 정확한 고도로 두 번 융합하지 않는다. 같은 sensor 가 이미 EKF 에 들어갔다면 강한 상관이 있다.

## 고도 기반 기하

camera ray r 에 대해 평면 n·p+d=0 의 교점은 `λ=−(n·p_camera+d)/(n·R_world_camera r)`다. 분모가 작거나 camera 높이/평면이 불명확하면 거리 오차가 커져 계산을 거부한다. ToF 가 pad 를 보는데 range 를 camera ground height 로 넣으면 ground ray distance scale 이 작아져 장애물 거리와 gap 을 잘못 추정한다. EKF Z 도 이미 같은 잘못된 ToF 융합의 영향을 받았을 수 있다.

Rover relative velocity 를 world 로 옮길 때 드론 자기 운동을 빼거나 더해야 한다. 드론 EKF velocity 가 moving surface 때문에 bias 되면 rover velocity 추정도 bias 된다. visual relative pose 와 같은 ego 로 만든 world state 를 독립 센서처럼 결합하지 않는다.

## 지연 제한

상태 근사 위치오차≈vD, 회전오차≈ωD, 거리 L 의 횡오차≈LωD 다. D 는 UNKNOWN 이며 후보 실험의 가정값과 구분한다. 저속·hover·반복 관측은 오차를 줄이지만 로버 자체 움직임이나 hover 전에 촬영된 backlog 를 제거하지 못한다. 따라서 M1 은 ID/bearing 부터, M2/Gate 는 staging 에서 확인, M3 terminal 은 별도 오차검증을 요구한다.
