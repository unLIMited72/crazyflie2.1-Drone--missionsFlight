# Hardware test plan — 미실행

이 문서는 다음 단계의 계획이다. 본 작업은 Flash/Radio 연결/ARM/모터/비행을 실행하지 않았다.
새 image 적용은 사용자의 별도 검토 이후 수행하며 아래 절차가 자동 실행 승인은 아니다.

1. 기존 source/BIN/ELF/TOC 및 이번 image SHA 확인. 복구용 baseline/cf2.bin 보관.
   CF2.1/Flow Deck v2 설치 위치·센서 offset, 현재 parameter export, propellers 제거 확인.
2. 기본 LEGACY에서 정상 부팅/584개 기존 로그+신규27개 확인. A-H30초 수신량과 jitter/drop/stale 비교.
   이전2999개 실측은 비교 기준이며 새 image 합격 증거로 재사용 금지.
3. 우드락/정지 패드 높이를 실제0.26m로 측정. 기체를 ground 기준0.60m에 고정해 raw ToF
   약0.60→0.34m 전환. E range는 원시 거리이고 I corrected는 ACTIVE에서 약0.60이어야 한다.
4. LEGACY→SHADOW를 각각 재초기화해 비교. SHADOW는 classification만 보여주고 원래 EKF update 유지.
   표면 전환 후 raw 고도를 따라가는 동작이 보일 수 있으므로 propellers 없는 bench에서만 한다.
5. ACTIVE/Guard ACTIVE 적용 전 EKF ground reference와 parameter readback/badCfg/resets를 확인.
   초기 UNKNOWN/ISOLATED는 정상 설계다. recovery=0이면 자동 NORMAL 복귀하지 않는다.
   recovery=1은 별도 평가: Ground 확인, 낮은 velocity covariance, fresh/valid Flow, NIS 및5연속 통과.
6. 정상 Ground recovery 후 PAD 후보 첫2개에서 NORMAL 유지,3번째 확인만이 아니라 actual update
   completion 뒤 ISOLATED인지 확인. atIsoCnt/atIsoLastMs와 flowProcCnt/guard rejectCnt 비교.
   격리 중 PMW dx/dy/SQUAL/Health가 계속 변하고 flowProcCnt는 멈춰야 한다.
7. Ground 복귀 후보/unknown/invalid에서 격리 유지, Ground actual update와 복구 gate 통과 후만 NORMAL.
   texureless/조명 변화/움직이는 패드/경사/가림/API error/긴 미갱신에서 잘못 복귀하지 않는지 확인.
8. Reset/parameter 변경/통신 단절/ToF 미갱신 시험. old confirmed PAD 재사용 금지,
   Host state 및 신규 diagnostic 캐시 무효화, schema/type mismatch fail-closed 확인.
9. I-L off/on 각각 A-H 수신률/host jitter,큐 rejection,CPU rate,stack watermark 비교.
   Commander20Hz 공존은 별도 승인된 안전 시험에서 수행; 이번 read-only receiver는 Commander를 구현하지 않는다.
10. 비행 시험 여부는 bench 결과와 안전 검토 후 결정. 수평 drift, EKF Z/Vz spike, 높은 variance,
    prolonged isolation/복구 실패 발생 시 해당 시험을 중단하고 비행 허용하지 않는다.
    계획된 격리 공간/안전 담당자/승인된 emergency 절차를 사용한다. Guard는 자동 착륙/모터정지를 하지 않는다.

정량 허용오차/최대 격리시간은 실제 센서 noise·IMU bias·미션 제어 안전거리로 시험 전에 결정한다.
이상적인 합성 Z=.600000 결과를 실기체 허용오차로 사용하지 않는다.
ToF만으로 touchdown 판정 금지. 로버 상대 위치/속도는 Host 영상 tracker와 결합하며 이동 표면속도
보상은 이 firmware에 없다. 충분한 독립 수평 관측 없이 장시간 ISOLATED 비행을 허용하지 않는다.

FLASH EXECUTED: NO
