# Hardware validation plan — 미실행 계획

이 문서는 다음 승인된 실기체 시험용 계획이다. 이번 작업에서 USB/Radio/JTAG/기체 접근, flash,
ARM/TAKEOFF/LAND/motor command를 실행하지 않았다. 후보 BIN은 비행 허가가 아니다.

1. 기존 검증 BIN/소스/TOC와 rollback 절차를 확보하고, 별도 flash 승인 후 프로펠러 제거 상태에서만 시작.
   실제 Ground에서 부팅, run2/mode3/pad.26/bootstrap1/postPad0과621 TOC 확인.
   이전 A-H 수신률을 먼저 측정한 뒤 선택 I-L/M-N 부하를 비교.
2. Ground 센서 실제 설치높이 .00~.03m에서 range.zrange/API status, Ground confirm, actual ToF updated,
   generation, Flow raw/readCount 증가, flowProcCnt 정지, LOW_HEIGHT 이유 확인.
   처음부터 PAD 위에 놓고 reset하는 오원점 사례를 포함; 단일 ToF로 식별 불가함을 운영절차로 통제.
3. 프로펠러 없이 수동 .05/.08/.10/.115/.13/.15/.20m 높이 sweep. 각 30초 raw motion/SQUAL/dt/age,
   recoveryNis/residual/covariance 및 Guard 판정을 수집. .10/.13 threshold 근거를 이때 확보.
   high 초과만으로 즉시 NORMAL인지 검사하지 말고 실제 연속5/flowProcCnt/updateCnt 증가를 확인.
4. invalid 단발/긴 구간/빛/표면질감/tilt/통신오류에서 source validity와 guard 전이 구분.
   300ms update drought 격리, hysteresis, 회복 실패 이유, NaN/Inf 설정 rollback을 확인.
5. 기체 실제 높이를 유지하고 정지 우드락 .26m를 아래로 이동. Ground .60/Pad .34 사례에서
   후보1/2 NORMAL, actual corrected scalar 이후ISO, raw값 유지, Z/Vz 급변, atIso 마지막 Flow 기록.
   반복/경사/모서리 UNKNOWN은 정상 표면과 구분. 접촉 여부를 ToF만으로 판정하지 않는다.
6. PAD 후 기본 postPad0에서 ISO 유지. 승인된 opt-in 비교에서 Ground3회+height+모델5회를 확인.
   PAD 중/복구 중/초기 bootstrap 후 EKF reset 및 parameter 변경 시 candidate/Ready 무효화,
   sticky PAD history와 양쪽 reset counters를 확인.
7. 각 단계 LEGACY/SHADOW/ACTIVE A/B 비교. 실제 수신률, packet loss/latency, 큐/CPU/task stack 측정.
   Commander20Hz 공존은 별도 승인된 프로펠러 제거 시험에서 수행. 본 receiver에는 제어기능이 없다.
8. 지상 XY velocity 이상/Flow 준비 실패이면 이륙하지 않는다. 현 구현에는 자동 초기 상승 권한
   정책이 없으므로 단순 MC.take_off 호출로 우회하지 않는다. 최종 reset 이후 준비 확인을 무효화하는
   MC 내부 reset 문제를 포함해 운영 startup owner를 별도 검토한다.
9. 이상 Z/Vz/장시간ISO/reset storm/telemetry loss이면 해당 시험을 중단하고 전원 안전 절차와
   기존 검증 펌웨어 복귀를 검토한다. Guard가 자동 emergency/motor stop을 수행한다고 기대하지 않는다.
10. 정지 패드/회복/Radio/초기 상승 정책 검증 후 별도 비행 승인을 받는다. 움직이는 로버 시험은 마지막.
    수평 drift, 영상 추적 상대속도, 표면 전환/접촉 판정 부재를 별도로 관리한다.

출하 gate: 현재 오프라인/빌드는 PASS, 실제 flight safety는 미검증. 임계값 완화/자동 초기 상승을
합성 시험 통과만으로 허용하지 않는다. 기존 실제 비행 유효율을 새 후보 결과로 재사용하지 않는다.


기준: 2026-11-17, HEAD `d794c5ca081d19aa1e1bbcb6fd4a3711784fb8b1`, branch `feature/a4-active-final-flight-candidate`, 미커밋 사용자 작업 보존. Final Candidate는 빌드 후보이며 비행 안전성 인증이 아니다. REAL HARDWARE VALIDATION: NOT PERFORMED. FLASH EXECUTED: NO.
