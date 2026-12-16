# R2 arena3 실행과 MuJoCo 감사

## 실제 파일과 실행 여부

CODE_VERIFIED: `$WORKSPACE/Drone/arena3.sh`는 현재 존재하지 않는다. find 로 확인한 실제 파일은 `$WORKSPACE/Drone/Dynamic-Drone-Mission-SITL/arena3.sh`이며 일반 파일(심볼릭 링크 아님), 실행권한 -rwxrwxr-x,593byte,mtime2026-11-15 02:15 이다. 사용자께서 루트에서 실행했던 당시의 링크·작업 디렉터리는 UNKNOWN 이다. 현재 루트에서 실행할 경로는 `./Dynamic-Drone-Mission-SITL/arena3.sh --gui`다. 이번에는 스크립트나 링크를 만들지 않았다.

실제 스크립트 전문:

```bash
#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
case "${1:---gui}" in
  --gui|--headless)
    MODE="${1:---gui}"
    if [ "$#" -gt 0 ]; then shift; fi
    exec ./run.sh start "$MODE" --profile competition-v3 --config virtual_aideck/config/arena_integrated_v3.json "$@"
    ;;
  stop|status) exec ./run.sh "$@" ;;
  --preview-gui) shift; exec Drone/bin/python scripts/arena_v3.py --gui "$@" ;;
  --check|--render|--help|-h) exec Drone/bin/python scripts/arena_v3.py "$@" ;;
  *) echo 'Usage: ./arena3.sh [--gui|--headless|--check|--render|--preview-gui|status|stop]'; exit 2 ;;
esac

```

## 실행 추적

```mermaid
flowchart TD
 A[project arena3.sh --gui] --> B[run.sh start profile competition-v3]
 B --> C[scripts/runtime_manager.py]
 C --> N[virtual_aideck/run.sh]
 N --> L[runtime/launcher/launcher.py]
 L --> F[localhost SITL firmware plus GVSoC adapter]
 L --> Source[camera_input/source.py --arena-config config_snapshot.json]
 Source --> Resolve[arena.config.resolve]
 Resolve --> Builder[arena.model_builder.build]
 Builder --> V3[competition.build_competition]
 V3 --> XML[run arena/scene.xml]
 XML --> CF[CrazySim attaches cf0_drone model]
 CF --> Viewer[MuJoCo passive viewer]
 C --> ROS[competition_v3.launch.py]
```

기본 JSON 은 `virtual_aideck/config/arena_integrated_v3.json`,scenario=integrated_v3 다. log_dir=virtual_aideck/runtime_logs,frame40Hz 설정,Flow Deck=true,firmwareUDP20150/CRTPUDP20050/cameraUDP15200/TCP5000 이다. GUI 에서 MUJOCO_GL=glfw,headless=egl 를선택한다. firmware 는 ego_firmware_surface_aware_v3/ON/cf2 다. 지상 ROS config 는 udp://127.0.0.1:20050 이며현재기본경로는실제 Crazyradio 나실기체 flash 를호출하지않는다. `--gui`가자동 ARM 을보내는코드는없다. 다만전체 sim/ROS 프로세스를시작하므로단순정적 viewer 와동일하지않다. `--preview-gui`만 scripts/arena_v3.py 의차량애니메이션검사모드다.

## 실제 XML 과 모델 종류

- 정적자산: `virtual_aideck/runtime/arena/vendor/sim_final/world.xml`,floor/marker asset;legacy 원본검증에쓰인다.
- v3 generator: `virtual_aideck/runtime/arena/competition.py`;layout 은 competition_layout.json 을읽고 arena.layout override 를적용한다. v3 geometry 는 legacy XML 을그대로로드한것이아니다.
- Native 생성물: `virtual_aideck/runtime_logs/20261115_022134_8be122/arena/scene.xml` 및 arena_manifest.json 이실제로있다. `.local/arena_integrated_v3/scene.xml`은별도검사생성물이다.
- runtime 의 scene.xml 은환경 MJCF 다. CrazySim 의 MjSpec attach 가실제드론 model/freejoint/camera/dynamics 를결합하므로환경 XML 만열면드론이없을수있다.

## 좌표·치수·출처

| 항목 | 현재 v3 값 | 분류 |
|---|---|---|
| World |시뮬레이션첫구역입구 X=0,진행+X,Y 좌우,Z 상향|제작자정의;실기체 EKF 와별개 |
|M1|X0~5,Y−2~2m|4×5m 공개규격에맞춘배치 |
|M2|X5~10,Y−2~2m|4×5m 공개규격에맞춘배치 |
|M3|X10~17,Y−2~2m|4×7m 공개규격에맞춘배치 |
|Z 경계|floor0,fence2.8m|2.8 은제작자가정;공식비행고도 UNKNOWN |
|Gate|X5/10,Y0,normal+X,opening1.5×2.2m|형상·크기·개수·접근측은가정 |
|Ring|center(6.2,−.65,1.2),innerD.9m,tube radius.025m|가정;48 capsule collision |
|Pillar|center(7.5,.65,.7),radius.16,height1.4m|가정 |
|Wall|center(8.7,−.55,.65),full .14×.96×1.3m|가정 |
|Spawn|(.8,−.75,.1),yaw0|초기 설정;ID1 방향 |
|ID1/ID2|(2.6,−.75,1.05)/(4.2,.75,1.05)|배치가정 |
|마커|ID0~5,21×20cm black print 해석|제작외형공개,code 크기해석은가정 |
|Vehicle|.322×.220×.251m,mast 제외|차량외형공개규격;세부차체가정 |
|Rover marker|차체좌표(.13,0,.85)m|.85 는중심높이가정;공개 70~100cm 계획 |
|Pad|center(−.02,0,.243),full .28×.20×.016m,top.251|지원면가정;공식착륙면 UNKNOWN |
|Rover route|중심(13.5,0),straight half-length2m,turn radius.65m|가정;capsule loop |
|Rover 초기|t=0 center(11.5,−.65,0),yaw0|motion.sample_distance(0)로결정 |
|속도|1m/s,start delay0|기본안내속도반영;route/가속모델은가정 |

로버는 mocap prescribed kinematic motion 이며드론은동적 freejoint 와 motormodel 이다. surfacevel 로이동접촉면속도를설정한다. 루프직선/원호접속에서 heading 은연속이나곡률·가속도는실차와다를수있다. Collision box 와흰프레임/가는 net strand 같은시각요소를구분한다. 투명망 collision 은장식가닥과달리연속장벽이다. 실제비행공간은장애물·rotor envelope 를빼야한다.

실제전방카메라는결합된드론의 cf0_fpv_cam,body+X .03m,fovy70°,native render324×244 다. competition_marker0~5 는검사용보조카메라이며 production FPV 가아니다.160×160 카메라보정과센서오차모델은후속개편대상이다.

## GUI 증거와 한계

이번환경에서 DISPLAY 는비어있어새 GUI 를띄우지않았다. 중복실행이나사용자프로세스종료도하지않았다. 저장된`.runtime/dynamic_drone/state.json`은 profile competition-v3,native_mode gui,config v3,관측 armed=false 와 camera 약 19.68Hz/CRTP 약 20Hz 를기록한다. 이것은당시 snapshot 이지현재실행상태가아니다.

같은 run 의 source.log 에는 ARENA_CONFIG integrated_v3,LIVE_OPENGL NVIDIA RTX4070,firmware connected 가있어과거렌더러및 simfirmware 연결근거다. run state 의최종 status=failed 이므로전체 session 이끝까지정상종료했다고주장하지않는다. 이번조사에서화면을직접보았다는증거는없다.

## Revision1 정정의 범위

원본 자료는 비공개,실행 model/builder 는 project/virtual_aideck,진입 script 는 project/arena3.sh 다. R1 은 XML 부재와 project v3 모델을이미구분했으므로‘모델전체가없다’는결론은채택하지않는다. 이번에는실제 run XML 과렌더로그까지추가확인했다. v3 를시나리오기반개발기준으로활용하되마커코드크기·실제고도·로버지원면·160camera·움직이는표면 Flow 오류는별도수정/검증이필요하다. 이번에는모델이나 config 를수정하지않았다.
