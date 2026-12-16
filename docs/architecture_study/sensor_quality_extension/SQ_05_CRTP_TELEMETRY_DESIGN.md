# 센서 Telemetry 와 Radio 부하 설계

## 분할과 우선순위

PROPOSED 초기안은 float Nav 와 Quaternion 을우선하고 p/q/r 을별도 block 에둔다. 모든값을하나로합치지않는다. 타입은 SQ01 의 B cached TOC/로컬정의기준이며현재기체 TOC 를후속확인한다.

| 우선순위·블록 | 변수·타입 | byte | 요청 시작 후보 |
|---|---|---:|---|
|P1 N|stateEstimate.{x,y,z,vx,vy,vz},6float|24|20Hz |
|P1 Q|stateEstimate.{qx,qy,qz,qw},4float|16|20Hz |
|P1 W|gyro.{x,y,z},3float|12|20Hz |
|P2 H|range.zrange u16,motion.squal u8,std float,outlierCount u8,pm.vbat float,supervisor.info u16|14|5Hz |
|P3 F|motion.deltaX/Y 2int16,shutter u16,maxRaw/minRaw/Rawsum/motion 4u8|10|5Hz |
|P3 I|kalman_pred.predNX/NY/measNX/NY,4float|16|5Hz |
|P3 C|kalman.varX/Y/Z/varPX/PY/PZ,6float|24|1Hz |
|P3 A|acc.x/y/z,3float|12|5Hz 필요시 |
|P3 Catt|kalman.varD0/1/2,3float|12|1Hz 필요시 |

N+Q+W=52byte 이므로 26byte 한블록불가. Q+W 도 28 로불가. Q+ToF=18 은가능하나 ToF 주기를 Q 와묶게된다. H14+acc12=26 도형식상가능하지만생산시각·진단주기가달라별도선택을권고한다.

## 계산 가능한 부하

P1 3blocks×20Hz + H5Hz →65packets/s,값 1110byte/s,4byte log prefix 포함 1370byte/s 다. F5Hz+I5Hz+C1Hz →추가 11packets/s,값 154byte/s,prefix44byte/s. 기본+진단은 76packets/s,값 1264byte/s,prefix 포함 1568byte/s 다. 여기에 A5Hz 면+60byte 값/+20prefix,+5packets 다. **RF·USB·ACK·재전송·명령·기타상태는제외**됐고실제명령 latency 를보장하지않는다.

압축 N 은 6int16=12byte,같은 20Hz 면값 240byte/s 절감. combined Ncompressed12+W12=24 로 packet 수를줄일수있지만 phase 별갱신/부호/범위검증비용이있다. compressedQuaternion 은별도 decoder 가필요하므로처음부터쓰지않는다. Float32 를부하한계에접근할때까지맹목유지하는것도아니다. 공존측정에따라선택한다.

## 주기 후보 비교

N/Q/W 는 10/20/30/50Hz,range 는 5/10/20/50Hz,Flowquality 는 5/10/20Hz,diagnostics 는 1/5/10Hz 를시험한다. B 의 5Hz 는그실험설정이지 radio 한계가아니다. 로컬 cfliblegacy10ms 단위에서정확 30Hz 는불가하므로요청 period 와실제표현주기를기록한다. source 의 update 보다높은 logging 은새정보를늘리지않는다.

ToF 와 health 를 H 에묶은초기안은 5Hz 라 surface-transition 진단에부족할수있다. 전이속도관측이필요하면 range u16+supervisor u16 의 4byte 별도 block 을 10/20Hz 로평가하고 H 에서중복을제거한다. 필요최저주기는전이시간·정지거리·command 부하로정한다. 임계값이나 20Hz 를검증완료권고치로표시하지않는다.

## 시험과축소

제어명령·영상·필수로그를동시에부하평가한다. count/rate 뿐아니라 maxgap,sourceage,hostjitter,commanddeadline miss,packetdrop,CPU,queue 길이를기록한다. highrate 변수를선택할때 health/diagnostic 을낮춰 P1 을보호하되실제 scheduler 우선순위는검증해야한다. 필수 block 결측은 validity 를떨어뜨리고다른 block 으로 freshness 를갱신하지않는다.

StageB customdiagnostic 은 Flowsample/accept/reject·ToFvalidity·resetepoch 의작은상태 block 부터설계한다. R2 의 latest-statecontract 는확장전후동일하고 availability 를갱신한다. 이번에는로그구성·firmware 를실제기체에적용하지않았다.
