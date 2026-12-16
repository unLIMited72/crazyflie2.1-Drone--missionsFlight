# Optical Flow 측정 품질과 항법 유효성

## 세 가지 독립 판단

PROPOSED: measurement quality(특징·노출·포화),EKF consistency(예측과측정잔차),navigation suitability(정지표면 가정 적합)를 분리한다. squal 이높고잔차도작은 moving surface 편향은가능하다. EKF 가이미편향된속도로적응하면작은 residual 은진실성을증명하지못한다.

CODE_VERIFIED 실제 Flow Deck v2 driver `crazyflie-firmware/src/deck/drivers/src/flowdeck_v1v2.c`는 currentMotion 을읽고 accpx=−deltaY,accpy=−deltaX 로장착축변환한다. |accpx|,|accpy|<100 의 outlier 조건,disable=false 와 motion==0xB0 일때 enqueue 한다. 이 100 은해당코드설정이며신규 sensortrust threshold 로채택하지않는다. squal 은현재이경로에서직접 accept gate 가아니다.

## 지표의 의미

| 지표 | 확인된 의미 | 사용과 한계 |
|---|---|---|
|motion.squal|uint8 특징 품질/수 지표|낮은 texture 후보;높아도표면운동가능 |
|motion.shutter|uint16 적분 cycles|광량/표면진단;긴적분=정확도보장아님 |
|motion.std|float 측정 noise 설정|fixed2 또는 shutter fit;실측오차의온라인 SD 아님 |
|motion.outlierCount|uint8 rejected 누적|wrap-delta 와 observation 기간필요;최근구간률은별도계산 |
|deltaX/Y|int16 raw sensor flow/frame|body 축/scale/시간변환후비교 |
|maxRaw/minRaw/Rawsum|uint8 영상명암통계|포화/저대비후보,공식절대신뢰 threshold 없음 |
|kalman_pred.pred/measNX/NY|float 모델예측/측정 flow|마지막 update 저장값;동일 sample/age 검증필요 |

adaptive 표준편차는로컬코드에서 0.0007984×shutter+0.4335,하한.1 이고 fixed 기본 2 다. 이식용공식권고성능수치가아니라검사한코드의경험식이다. squal 로 noise 를정하는다른식은주석처리돼있다. 활성식과주석을혼동하지않는다.

## Innovation 과 채택 여부

mm_flow.c 는 measuredNX=flow.dpixelx×.1,measuredNY 도같은 scale 이다. 예측은 dt,Npix35,thetapix.71674,bodyvelocity/height,roll/pitch gyro 를포함한다. raw delta 를 predNX 에서그대로빼지않는다. 변환·integration interval 이일치하는 pred/meas 쌍의잔차를확인해야하며단순비동기로그의차이는진단근사다. 이 core 에는두 scalarupdate 가있으며잔차가큰경우항상명시 reject 한다고판정하지않는다. 실제 enqueue 됐는지와 update 됐는지는 quality 와별도정보다.

vTaskDelay10ticks 는실수신 100Hz 보장이아니며 Flow 생산,EKFqueue 소비,log 타이머가다르다. pred/meas 가정지된채로그만 fresh 해질수있다. StageB 에 sample_seq,dt,enqueued,accepted,reason 을추가하면관측가능성이개선된다.

## Moving surface

단순수평모형에서센서는 v_drone−v_surface 에반응한다. 정지지면모델이이를 v_drone 으로해석하면 v_est≈v_drone−v_surface 의편향이생길수있다(축/높이/회전조건에따른근사). 로버와같이 1m/s 로이동해상대표면운동이 0 인경우정지로잘못추정할수있다. 같은 EKF 로 world 변환한 roverstate 도동시에틀려독립검증으로쓸수없다.

PROPOSED 분류:STATIC_GROUND,LOW_TEXTURE_SURFACE,MOVING_SURFACE_SUSPECTED,HEIGHT_TRANSITION,FLOW_INCONSISTENT,FLOW_UNAVAILABLE. map/rover overlap,ToF surface,예상 motion,IMU/gyro 와 image relativepose 를함께사용한다. 로버가전방카메라에보인다는것만으로하향 Flow 가차체를본다고단정하지않는다. 실제 footprint overlap 과시야·높이를평가한다.

## Host 와 Onboard 의역할

Host 가의심 flow 를무시해도이미온보드 EKF 에융합된오류는복구되지않는다. groundmonitor 는항법 confidence 저하·속도/통과/하강제한·안전재관측을수행한다. 오염된 EKF 로 HOLD 해도정지 worldpose 가보장되지않는다. 안전한환경에서측정기준을회복하고재등록/재초기화를검토한다. 비행중자동 reset 은기본안이아니다.

motion.disable/adaptive/flowStdFixed 는저장된 Param TOC 에도있다. 그러나사용가능성과비행중안전한변경은다르다. 갑작스러운 disable 은 XY 관측을없애 drift 를늘릴수있다. StageB 는관측별 noise/acceptance 와대체추정/복구 hysteresis 를설계한뒤검증하고,통신으로급히토글하는방법을기본으로두지않는다.
