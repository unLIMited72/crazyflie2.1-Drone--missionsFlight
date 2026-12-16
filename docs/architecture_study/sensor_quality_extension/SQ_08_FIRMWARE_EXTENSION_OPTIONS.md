# Firmware 확장 선택과 이식 범위

## 네 종류를 구분

| 종류 | 확인 수준 | ToF/Flow 처리 |
|---|---|---|
|Official 현재문서/master|공식자료확인;로컬 fork 와버전차이가능|표준 state/driver/diagnostic 항목 |
|현재실기체|binary/hash/config UNKNOWN;B 과거 TOC 만있음|현재 acceptance/센서정책미확인 |
|SITL Frozen A4|로컬 source 와 version/manifest 확인|CONFIG_PLATFORM_SITL surface model·flowheight 수정 |
|Proposed Extended|설계만있음|표준인터페이스유지+diagnostic+검증된 selectivereject |

CODE_VERIFIED: Frozen mm_tof 는 raw/ corrected/innovation/corrInnov/accepted/surface/rejects/switches 를 SITL 조건부로노출한다. Hybridconfirmation 은측정거부를통해 EKF 수정을보류한다. Frozen mm_flow 는 SITL 에서 surfaceheight 를빼 relativeheight 로 flow scale 을쓴다. 그러나 compute_flow simulator 는차체표면속도를빼지않아실제 moving surfacebias 를충분히재현하지못한다. 기존성공만으로실기체이식안전성을주장하지않는다.

## Option A 무수정 우선

표준 position/velocity/quaternion/gyro/ToF/Flowquality/covariance 를 TOC 검사후읽는다. host 에서 quality/suitability 와 stageguard 를계산하고 frame completion snapshot 으로 perception 에전달한다. p/q/r 이나 XY 전송을위해처음부터 firmware 를수정할필요는없다. 다만 RangeStatus/실제 measurement acceptance/source-seq 가없으면그판정은 UNKNOWN 으로남긴다.

## Option B 확장 우선순위

1. **관측성부터**: ToF driver RangeMilliMeter,RangeStatus,signal/sigma,measurementseq/time,enqueue flag 와 rejection reason 을작은진단 group 으로추가한다.
2. Flow 의 sample seq,dt,raw→body 변환값,std,enqueue/accept/reject·reason,동일 samplepred/meas/residual 을노출한다.
3. estimator reset epoch,type/health,field update freshness 를추가해 stale/reboot/재초기화를명확히한다.
4. 이후실제표면모델과대체관측이검증되면 ToFsurface 분류·noise/reject 를기내에추가한다. ground/pad 두높이만알고있는 classifier 를임의장애물전반으로확장하지않는다.
5. movingFlow selectivefusion 은기내관측시각에서실행가능한조건과 state/표면 evidence 를설계한다. groundWi-Fi 지연상황에서 host 명령으로급히토글하는방법은초기안이아니다.

Logging Group 확장은기존 CRTP 도구/TOC 와호환성이좋다. custompacket 은원자적대량 state 가꼭필요할때 version,size,endianness,CRC,backpressure 를포함해별도선택한다. 기존 stateEstimate 의단위·frame 을바꾸지않는다.

## 안정성과 실패 정책

센서 noise 증가/reject 는추정오염을줄일수있으나정보손실을늘린다. Flowdisable 로이미잘못된 XY 가원래값으로돌아오지않는다. EKFreset 은지도등록/명령목표를무효화하므로자동비행중일반복구로쓰지않는다. filter 전환·noise 변경·surface 보정은 step discontinuity 를만들수있어 continuity 제약과 onboardfallback 을검증한다. StageA 와 B 모두 ROSavailability/provenance 만확장하고상위미션 contract 를유지한다.

이번에는 source 수정·compile·flash·parameter 쓰기·기체접속을수행하지않았다. 이식가치는 raw 진단분리·temporalconfirmation·measurementgate 구조에있으며숫자와 SITL 전용분류를그대로복사하는것에는없다.
