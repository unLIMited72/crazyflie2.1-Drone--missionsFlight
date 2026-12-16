# Ground bootstrap

`src/modules/src/kalman_core/tof_surface_model.c::tofSurfaceModelUpdate`는 실제 surface 후보가
Ground/Pad일 때만 same-surface 수용한다. candidate UNKNOWN이면 pending을 해제하고 update 보류.
UNKNOWN→UNKNOWN은 실제 높이 참조가 없으므로 accepted가 될 수 없다.

초기 Z=0, raw 0..3cm이면 inferredH=Z-raw*c가 -0.03..0m로 groundH=0의 surfTol=.06 안에 있다.
기존 confirmation=3, World |Vz|<=.35, metadata freshness, variance finite 조건을 통과한 뒤
기존 `kalmanCoreScalarUpdate`가 ToF로 Z/covariance를 보정한다. 직접 Z=raw 대입 없음.
실제 kalmanCoreInit 초기 Pzz=1을 사용하는 native 시험에서 이 경로를 검증했다.
raw0은 합성 valid metadata 사례이며 실제 VL53L1 API에서 0이 항상 유효하다는 뜻은 아니다.
Z0/raw.20처럼 tolerance 밖의 초기 측정은 계속 UNKNOWN/reject한다.

## 관측 가능성의 한계

바닥에서 센서 높이 .02m와 로버 위 센서 높이 .02m는 초기 Z0/ToF만으로 구별할 수 없다.
따라서 이 bootstrap은 **실제로 Ground에서 부팅/최종 reset했다는 외부 전제**를 요구한다.
임의의 초기 높이를 Ground로 강제하는 별도 heuristic은 없다. 높은 곳에서 cold reset하면 정상
Ground도 UNKNOWN에 머물 수 있다. `.06m` tolerance보다 작은 미지의 표면 높이는 구별 불가능하다.
이런 한계를 표면 확정 flag 하나로 해결했다고 주장하지 않는다.

`a4_fusion.c::a4TofComplete`의 Ground scalar 완료는 GROUND_READY의 일부 근거일 뿐이다.
지상 raw가 .01~.03m이면 minFlowHeight .10보다 작아 Flow는 ISOLATED.
Flow 정상 재진입은 13cm 초과 및 실제 모델 정합성 5연속을 요구한다.
최근 비행 snapshot ground valid0/100은 이 상태를 고려한 합성 시험의 근거이고 전체 PMW 샘플
유효율이 아니다. 지상 격리를 공중 영구 격리의 근거로 사용하지 않는다.

기존 펌웨어에는 raw Flow 품질을 보장하는 정지 지상 zero-velocity 보정이 이 변경으로 추가되지 않았다.
MotionCommander 초기 reset 또는 Ground 확인만으로 XY velocity가 정확해진다고 가정하지 않는다.
Readiness는 stationarity/velocity/covariance도 따로 검사한다. 자동 초기 상승, 수평 제어권 제한,
PID gain 변경은 근거 부족으로 미구현. 준비 실패는 새 Host 모듈에서 blocked로 반환한다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
