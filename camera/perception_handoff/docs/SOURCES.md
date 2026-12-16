# 근거
수치와 품질 판단의 일차 근거는 evidence/의 실제 분석 보고서다. 하드웨어 설정 및 이후 AE 실행/플래시 상태는 사용자가 제공한 JTAG 로그를 따른다.

- OpenCV calibration / projection: https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html
- Bitcraze NanoCockpit streamer: https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/examples/nanocockpit/streamer/
- Bitcraze flashing: https://www.bitcraze.io/documentation/repository/aideck-gap8-examples/master/development/flashing/
- Himax HM01B0: https://www.himax.com.tw/products/cmos-image-sensor/always-on-vision-sensors/hm01b0/

보고서의 절대 경로는 작성 당시 /home/lab 또는 과거 ~ 환경의 원본 추적 정보다. 전체 녹화는 ZIP에 포함하지 않았다. calibration_scripts는 원본 재분석용 자료이며 실행 전 원본 경로와 의존성을 확인해야 한다. ZIP의 examples는 패키지 상대 경로를 사용한다.
