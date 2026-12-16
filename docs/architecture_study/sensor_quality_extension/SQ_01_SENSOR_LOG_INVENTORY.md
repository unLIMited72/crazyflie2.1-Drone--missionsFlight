# 센서 및 상태 Log Inventory

2026-11-15 · CODE_VERIFIED 는 로컬 소스, RECORDED_TOC 는 제공 ZIP 의 과거 캐시, MEASURED 는 CSV 에 실제 기록된 값, OFFICIAL_REFERENCE 는 현재 공식 문서, PROPOSED 는 새 설계다. 현재 실기체에는 접속하지 않았으므로 CURRENT_LIVE_TOC 는 전부 UNKNOWN 이다. 캐시 존재와 실제 샘플 수신을 구분한다.

## 공식 자료와 버전 경계

[공식 Logs](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/logs/), [공식 Params](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/api/params/), [Estimator 설명](https://www.bitcraze.io/documentation/repository/crazyflie-firmware/master/functional-areas/sensor-to-control/state_estimators/), [firmware 저장소](https://github.com/bitcraze/crazyflie-firmware), [cflib 저장소](https://github.com/bitcraze/crazyflie-lib-python)를 확인했다. 공식 master 는 mutable 이고 실제 탑재 binary 의 TOC 가 최종 기준이다. 아래 상세 정의는 로컬 코드와 저장 TOC 를 기준으로 한다. 최신 문서는 PX 가 body velocity 임을 확인하고, motion.disable/adaptive/flowStdFixed 설정을 제공한다. 최신 Params 의 persistent 표시 등은 로컬 소스와 다를 수 있다.

로컬 deps/external_repositories.lock.json 은 firmware fork llanesc commit aa6571dc465f06f7d1f9aaf7b0b861fbcd1b3d67 을 고정한다. Frozen version.c 는 aa6571dc465f/v1.2-alpha +24 를 기록하지만 사용자 수정까지 해당 commit 으로 재현된다는 뜻은 아니다. 실제 기체 firmware hash/빌드 config 는 UNKNOWN 이다. 아래 소스 경로는 실제 파일이며 줄 번호를 포함한다.

B ZIP: `radio/toc_cache/C8D86C1E.json`은 LogTocElement, `5FA6F22C.json`은 ParamTocElement 다. 캐시는 과거 기체의 기능 증거지만 현재 같은 firmware 임을 보장하지 않는다. CSV 에는 position/velocity·stabilizer Euler·battery·ToF 가 기록됐고 gyro/Flow diagnostics 의 실제 샘플은 없다. tofSurface 는 B 캐시에 없다.

## 항목별 Inventory

단위는 그룹별로 여러 필드가 다른 경우 행에 범주를 함께 적었다. 상세 의미·생산 주기는 아래 해설을 따른다. `source pointer`는 어떤 변수에서 값을 읽는지 보여 주며 원천이 EKF 인지 센서인지 구분한다.

| 변수 | 자료형 | 단위 | 좌표계 | CRTP 가능 | 실제 TOC 확인 수준 | 코드 위치 / source pointer |
|---|---|---|---|---|---|---|
| `acc.x` | LOG_FLOAT | G | body specific force | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:577 `&sensorData.acc.x` |
| `acc.y` | LOG_FLOAT | G | body specific force | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:582 `&sensorData.acc.y` |
| `acc.z` | LOG_FLOAT | G | body specific force | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:587 `&sensorData.acc.z` |
| `baro.asl` | LOG_FLOAT | m ASL | barometric reference | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:611 `&sensorData.baro.asl` |
| `baro.temp` | LOG_FLOAT | degC | barometric reference | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:616 `&sensorData.baro.temperature` |
| `baro.pressure` | LOG_FLOAT | mbar | barometric reference | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:621 `&sensorData.baro.pressure` |
| `gyro.x` | LOG_FLOAT | deg/s | body sensor-aligned filtered axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:637 `&sensorData.gyro.x` |
| `gyro.y` | LOG_FLOAT | deg/s | body sensor-aligned filtered axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:642 `&sensorData.gyro.y` |
| `gyro.z` | LOG_FLOAT | deg/s | body sensor-aligned filtered axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:647 `&sensorData.gyro.z` |
| `stateEstimate.x` | LOG_FLOAT | m | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:692 `&state.position.x` |
| `stateEstimate.y` | LOG_FLOAT | m | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:697 `&state.position.y` |
| `stateEstimate.z` | LOG_FLOAT | m | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:702 `&state.position.z` |
| `stateEstimate.vx` | LOG_FLOAT | m/s | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:707 `&state.velocity.x` |
| `stateEstimate.vy` | LOG_FLOAT | m/s | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:712 `&state.velocity.y` |
| `stateEstimate.vz` | LOG_FLOAT | m/s | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:717 `&state.velocity.z` |
| `stateEstimate.ax` | LOG_FLOAT | G (world; Z 중력 제거) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:722 `&state.acc.x` |
| `stateEstimate.ay` | LOG_FLOAT | G (world; Z 중력 제거) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:727 `&state.acc.y` |
| `stateEstimate.az` | LOG_FLOAT | G (world; Z 중력 제거) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:732 `&state.acc.z` |
| `stateEstimate.roll` | LOG_FLOAT | deg (pitch legacy) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:737 `&state.attitude.roll` |
| `stateEstimate.pitch` | LOG_FLOAT | deg (pitch legacy) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:742 `&state.attitude.pitch` |
| `stateEstimate.yaw` | LOG_FLOAT | deg (pitch legacy) | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:747 `&state.attitude.yaw` |
| `stateEstimate.qx` | LOG_FLOAT | dimensionless | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:752 `&state.attitudeQuaternion.x` |
| `stateEstimate.qy` | LOG_FLOAT | dimensionless | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:757 `&state.attitudeQuaternion.y` |
| `stateEstimate.qz` | LOG_FLOAT | dimensionless | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:762 `&state.attitudeQuaternion.z` |
| `stateEstimate.qw` | LOG_FLOAT | dimensionless | local EKF world/body orientation | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:767 `&state.attitudeQuaternion.w` |
| `stateEstimateZ.x` | LOG_INT16 | mm | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:782 `&stateCompressed.x` |
| `stateEstimateZ.y` | LOG_INT16 | mm | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:787 `&stateCompressed.y` |
| `stateEstimateZ.z` | LOG_INT16 | mm | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:792 `&stateCompressed.z` |
| `stateEstimateZ.vx` | LOG_INT16 | mm/s | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:797 `&stateCompressed.vx` |
| `stateEstimateZ.vy` | LOG_INT16 | mm/s | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:802 `&stateCompressed.vy` |
| `stateEstimateZ.vz` | LOG_INT16 | mm/s | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:807 `&stateCompressed.vz` |
| `stateEstimateZ.ax` | LOG_INT16 | mm/s² (az 중력 포함) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:812 `&stateCompressed.ax` |
| `stateEstimateZ.ay` | LOG_INT16 | mm/s² (az 중력 포함) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:817 `&stateCompressed.ay` |
| `stateEstimateZ.az` | LOG_INT16 | mm/s² (az 중력 포함) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:822 `&stateCompressed.az` |
| `stateEstimateZ.quat` | LOG_UINT32 | packed uint32 | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:827 `&stateCompressed.quat` |
| `stateEstimateZ.rateRoll` | LOG_INT16 | mrad/s (pitch 부호 주의) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:832 `&stateCompressed.rateRoll` |
| `stateEstimateZ.ratePitch` | LOG_INT16 | mrad/s (pitch 부호 주의) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:837 `&stateCompressed.ratePitch` |
| `stateEstimateZ.rateYaw` | LOG_INT16 | mrad/s (pitch 부호 주의) | local EKF world; legacy pitch rate 주의 | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | stabilizer.c:842 `&stateCompressed.rateYaw` |
| `kalman.stateX` | LOG_FLOAT | m | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:404 `&coreData.S[KC_STATE_X]` |
| `kalman.stateY` | LOG_FLOAT | m | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:410 `&coreData.S[KC_STATE_Y]` |
| `kalman.stateZ` | LOG_FLOAT | m | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:416 `&coreData.S[KC_STATE_Z]` |
| `kalman.statePX` | LOG_FLOAT | m/s | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:422 `&coreData.S[KC_STATE_PX]` |
| `kalman.statePY` | LOG_FLOAT | m/s | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:428 `&coreData.S[KC_STATE_PY]` |
| `kalman.statePZ` | LOG_FLOAT | m/s | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:434 `&coreData.S[KC_STATE_PZ]` |
| `kalman.stateD0` | LOG_FLOAT | rad | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:438 `&coreData.S[KC_STATE_D0]` |
| `kalman.stateD1` | LOG_FLOAT | rad | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:442 `&coreData.S[KC_STATE_D1]` |
| `kalman.stateD2` | LOG_FLOAT | rad | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:446 `&coreData.S[KC_STATE_D2]` |
| `kalman.varX` | LOG_FLOAT | m² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:450 `&coreData.P[KC_STATE_X][KC_STATE_X]` |
| `kalman.varY` | LOG_FLOAT | m² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:454 `&coreData.P[KC_STATE_Y][KC_STATE_Y]` |
| `kalman.varZ` | LOG_FLOAT | m² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:458 `&coreData.P[KC_STATE_Z][KC_STATE_Z]` |
| `kalman.varPX` | LOG_FLOAT | (m/s)² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:462 `&coreData.P[KC_STATE_PX][KC_STATE_PX]` |
| `kalman.varPY` | LOG_FLOAT | (m/s)² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:466 `&coreData.P[KC_STATE_PY][KC_STATE_PY]` |
| `kalman.varPZ` | LOG_FLOAT | (m/s)² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:470 `&coreData.P[KC_STATE_PZ][KC_STATE_PZ]` |
| `kalman.varD0` | LOG_FLOAT | rad² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:474 `&coreData.P[KC_STATE_D0][KC_STATE_D0]` |
| `kalman.varD1` | LOG_FLOAT | rad² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:478 `&coreData.P[KC_STATE_D1][KC_STATE_D1]` |
| `kalman.varD2` | LOG_FLOAT | rad² | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:482 `&coreData.P[KC_STATE_D2][KC_STATE_D2]` |
| `kalman.q0` | LOG_FLOAT | dimensionless | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:486 `&coreData.q[0]` |
| `kalman.q1` | LOG_FLOAT | dimensionless | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:490 `&coreData.q[1]` |
| `kalman.q2` | LOG_FLOAT | dimensionless | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:494 `&coreData.q[2]` |
| `kalman.q3` | LOG_FLOAT | dimensionless | EKF internal | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | estimator_kalman.c:498 `&coreData.q[3]` |
| `kalman_pred.predNX` | LOG_FLOAT | scaled flow pixels per integration interval | EKF flow model | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | mm_flow.c:113 `&predictedNX` |
| `kalman_pred.predNY` | LOG_FLOAT | scaled flow pixels per integration interval | EKF flow model | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | mm_flow.c:119 `&predictedNY` |
| `kalman_pred.measNX` | LOG_FLOAT | scaled flow pixels per integration interval | EKF flow model | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | mm_flow.c:125 `&measuredNX` |
| `kalman_pred.measNY` | LOG_FLOAT | scaled flow pixels per integration interval | EKF flow model | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | mm_flow.c:131 `&measuredNY` |
| `range.front` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:66 `&ranges[rangeFront]` |
| `range.back` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:71 `&ranges[rangeBack]` |
| `range.up` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:76 `&ranges[rangeUp]` |
| `range.left` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:81 `&ranges[rangeLeft]` |
| `range.right` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:86 `&ranges[rangeRight]` |
| `range.zrange` | LOG_UINT16 | mm | sensor range direction | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | range.c:91 `&ranges[rangeDown]` |
| `motion.motion` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:266 `&currentMotion.motion` |
| `motion.deltaX` | LOG_INT16 | sensor flow/frame | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:270 `&currentMotion.deltaX` |
| `motion.deltaY` | LOG_INT16 | sensor flow/frame | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:274 `&currentMotion.deltaY` |
| `motion.shutter` | LOG_UINT16 | sensor clock cycles | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:278 `&currentMotion.shutter` |
| `motion.maxRaw` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:282 `&currentMotion.maxRawData` |
| `motion.minRaw` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:286 `&currentMotion.minRawData` |
| `motion.Rawsum` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:290 `&currentMotion.rawDataSum` |
| `motion.outlierCount` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:294 `&outlierCount` |
| `motion.squal` | LOG_UINT8 | count/byte indicator | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:298 `&currentMotion.squal` |
| `motion.std` | LOG_FLOAT | configured raw-flow noise scale | PMW3901 sensor axes | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | flowdeck_v1v2.c:302 `&stdFlow` |
| `supervisor.info` | LOG_UINT16 | info bitmask; accNorm source-dependent | onboard state | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | supervisor.c:531 `&supervisorMem.infoBitfield` |
| `pm.vbat` | LOG_FLOAT | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:510 `&batteryVoltage` |
| `pm.vbatMV` | LOG_UINT16 | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:514 `&batteryVoltageMV` |
| `pm.extVbat` | LOG_FLOAT | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:518 `&extBatteryVoltage` |
| `pm.extVbatMV` | LOG_UINT16 | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:522 `&extBatteryVoltageMV` |
| `pm.extCurr` | LOG_FLOAT | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:526 `&extBatteryCurrent` |
| `pm.chargeCurrent` | LOG_FLOAT | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:530 `&pmSyslinkInfo.chargeCurrent` |
| `pm.state` | LOG_INT8 | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:542 `&pmState` |
| `pm.batteryLevel` | LOG_UINT8 | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 있음; 현재 UNKNOWN | pm_stm32f4.c:546 `&batteryLevel` |
| `pm.temp` | LOG_FLOAT | V/mV/A or state enum | power subsystem | 가능(빌드 조건부) | B cache 없음; 현재 UNKNOWN | pm_stm32f4.c:551 `&temp` |
| `tofSurface.raw` | LOG_FLOAT | m | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:150 `&rawDistance` |
| `tofSurface.corrected` | LOG_FLOAT | m | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:151 `&correctedDistance` |
| `tofSurface.innovation` | LOG_FLOAT | m | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:152 `&rawInnovation` |
| `tofSurface.corrInnov` | LOG_FLOAT | m | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:153 `&correctedInnovation` |
| `tofSurface.inferredH` | LOG_FLOAT | m | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:154 `&inferredSurfaceHeight` |
| `tofSurface.accepted` | LOG_UINT8 | boolean | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:155 `&measurementAccepted` |
| `tofSurface.surface` | LOG_UINT8 | enum | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:156 `&classifiedSurface` |
| `tofSurface.rejects` | LOG_UINT32 | count | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:157 `&rejectionCount` |
| `tofSurface.switches` | LOG_UINT32 | count | EKF ToF model | SITL 조건부 | B cache 없음; 현재 UNKNOWN | mm_tof.c:158 `&switchCount` |

## 변수의 물리적 의미와 사용 목적

- stateEstimate.x/y/z 는 state.position(m), vx/vy/vz 는 state.velocity(m/s)다. kalmanCoreExternalizeState 는 내부 body velocity 를 R 로 회전해 local world 로 출력한다. stateEstimate 의 모든 필드가 모든 estimator 에서 갱신되는 것은 아니다.
- kalman.stateX/Y/Z 는 위치, statePX/PY/PZ 는 **body 속도**다. P 라는 이름을 position 으로 해석하면 안 된다. varX/Y/Z 는 위치 분산 m², varPX/PY/PZ 는 body 속도 분산 (m/s)², varD0/1/2 는 작은 자세오차 분산 rad²다. 작은 covariance 는 잘못된 이동 표면 모델의 진실성을 보증하지 않는다.
- roll/pitch/yaw 는 deg 다. ExternalizeState 가 pitch 에 음수를 붙이는 legacy convention 이므로 quaternion 을 navigation 의 기본 표현으로 사용한다. quaternion 은 body→local world R 에 대응하며 qx/qy/qz/qw 순서를 명시한다.
- gyro.x/y/z 는 sensorData.gyro 의 필터 후 deg/s 값이다. p/q/r 은 각각 body X/Y/Z 각속도이며 ROS 에서 π/180 을 곱한다. EKF 회전식과 장착축을 대조하고 정지/단축회전 시험으로 부호를 검증한다. stateEstimateZ.ratePitch 는 압축 단계에서 gyro.y 에 **음수**를 붙이므로 gyro.y 의 단순압축 대체가 아니다.
- acc.x/y/z 는 정렬·필터된 body accelerometer G, 중력에 의한 specific force 를 포함한다. 정지 수평에서 약 +1G Z 가 가능하다. raw ADC 와 다르다. stateEstimate.ax/ay/az 는 이 센서값을 world 로 회전한 G 이며 z 에서 1G 를 뺀다. 위치의 수치 미분이나 별도 독립 acceleration sensor 가 아니다. SI 변환은 g 를 곱하되 중력 보정을 두 번 하지 않는다.
- stateEstimateZ 의 위치/속도는 int16 에 1000 을 곱해 저장: 해상도 1mm/1mm/s, 약±32.768m 또는 m/s 범위. casting/overflow 를 확인해야 한다. 압축 ax/ay/az 의 소스는 G×9.81×1000 이며 문서의 mm/s 표기는 차원상 부정확하다. az 압축은+1G 를 다시 포함한다. 초기안은 float 를 권고한다.
- range.zrange 는 rangeSet 버퍼의 uint16 mm 다. zranger2.c 는 VL53L1 라이브러리 RangeMilliMeter 를 읽고 rangeSet 에 저장한 다음 <5000mm 일 때 estimator enqueue 한다. 센서 register raw, RangeStatus, signal rate, sigma 가 아니다. invalid 경우에도 마지막 출력이 남을 수 있으며 별도 validity/sequence 가 필요하다.
- baro.asl 은 sea-level 기준 계산 높이, pressure 는 mbar 이며 local EKF z 또는 pad clearance 와 같지 않다. posEstAlt 는 다른 altitude estimator 경로의 상태일 수 있어 현재 EKF 출력으로 대체하지 않는다.
- motion.deltaX/Y 는 driver currentMotion 원축이고 EKF enqueue 에는 accpx=-deltaY, accpy=-deltaX 변환과 FLOW_RESOLUTION=0.1 이 적용된다. kalman_pred.measNX/NY 와 raw delta 를 그대로 빼지 않는다. pred/measurement 로그는 마지막 업데이트 값이며 source age/sequence 없이는 같은 measurement 쌍인지 보장되지 않는다.
- squal 은 특징 지표, shutter 는 적분 clock cycles, maxRaw/minRaw/Rawsum 은 광도 통계다. 높은 squal 은 움직이는 표면에서도 나올 수 있다. std 는 EKF 에 지정하는 측정 noise 이며 실시간 잔차의 표준편차가 아니다. 기본 fixed2.0 또는 adaptive shutter fit 이다. outlierCount 는 uint8 누적 rejected counter 로 wrap 하며 최근 1 초 수가 아니다.
- supervisor.info 는 uint16 bitmask 이며 실제 센서 validity 전체를 제공하지 않는다. pm.vbat 등은 health 용이다. estimator 종류는 parameter stabilizer.estimator 등과 버전 확인으로 읽으며, 단순 bool estimator_valid 가 모든 버전에서 제공된다고 가정하지 않는다.

## 생산 주기와 수신 주기

로컬 estimator_kalman.c 의 predict schedule 은 100Hz 다. stabilizer 의 센서 처리와 externalize·logger callback 은 서로 다른 schedule 이다. real flow driver 는 vTaskDelay(10) ticks, zranger2 는 25ms/timing budget 을 쓰므로 nominal 주기를 실제 생산 보장 Hz 로 기록하지 않는다. CRTP5/10/20/30/50Hz 는 host 요청 후보이며 동일값 반복이나 packet 누락 가능하다. 변수별 source update counter 가 없으면 값이 일정한 것과 새 측정이 없는 것을 구분할 수 없다. 제어+영상+logging 동시 부하에서 선택한다.

## Raw 와 진단 기능의 경계

현재 TOC 에 표준 position/velocity/quaternion/gyro·Flow 품질·일부 covariance 가 있으므로 Stage A 는 펌웨어 수정 없이 시작 가능하다. 센서 sample epoch, 실제 Flow enqueue/accept flag, ToF RangeStatus/sigma, reset epoch, 원자적 pred/meas residual pair 는 Stage B 확장 후보다. Frozen A4 mm_tof 의 tofSurface 로그와 입력 보정은 CONFIG_PLATFORM_SITL 조건부이며 일반 실물 빌드에 자동으로 적용되지 않는다. 현재 기체 제공 여부를 확인했다고 표현하지 않는다.

## 추가 조건부 로그와 해석

- posEstAlt 정의 position_estimator_altitude.c:127: `LOG_ADD(LOG_FLOAT, estimatedZ, &state.estimatedZ)`
- posEstAlt 정의 position_estimator_altitude.c:128: `LOG_ADD(LOG_FLOAT, estVZ, &state.estimatedVZ)`
- posEstAlt 정의 position_estimator_altitude.c:129: `LOG_ADD(LOG_FLOAT, velocityZ, &state.velocityZ)`
- sensorFilter 정의 estimator_ukf.c:1572: `LOG_ADD(LOG_FLOAT, dxPx, &meas_NX)`
- sensorFilter 정의 estimator_ukf.c:1573: `LOG_ADD(LOG_FLOAT, dyPx, &meas_NY)`
- sensorFilter 정의 estimator_ukf.c:1574: `LOG_ADD(LOG_FLOAT, dxPxPred, &pred_NX)`
- sensorFilter 정의 estimator_ukf.c:1575: `LOG_ADD(LOG_FLOAT, dyPxPred, &pred_NY)`
- sensorFilter 정의 estimator_ukf.c:1576: `LOG_ADD(LOG_FLOAT, distPred, &predDist)`
- sensorFilter 정의 estimator_ukf.c:1577: `LOG_ADD(LOG_FLOAT, distMeas, &measDist)`
- sensorFilter 정의 estimator_ukf.c:1578: `LOG_ADD(LOG_FLOAT, baroHeight, &baroOut)`
- sensorFilter 정의 estimator_ukf.c:1579: `LOG_ADD(LOG_FLOAT, innoChFlow_x, &innoCheckFlow_x)`
- sensorFilter 정의 estimator_ukf.c:1580: `LOG_ADD(LOG_FLOAT, innoChFlow_y, &innoCheckFlow_y)`
- sensorFilter 정의 estimator_ukf.c:1581: `LOG_ADD(LOG_FLOAT, innoChTof, &innoCheckTof)`
- sensorFilter 정의 estimator_ukf.c:1582: `LOG_ADD(LOG_FLOAT, distTWR, &distanceTWR)`

sensorFilter 는 UKF 실험경로로서 EKF 활성상태에서유효진단이라고가정하지않는다. B Log cache 에는 sensorFilter 가없고현재 live 는 UNKNOWN 이다. posEstAlt3 개는 B cache 에있으나이는별도 altitude estimator 의값이며활성 EKFz 대신쓰지않는다. Frozen A4 의 kalman_pred.surfaceH/relativeH 는 SITLheight 연계추가로그로 standard B cache 에없다. 상세목적은 SQ03/SQ04 를참조한다. outlierCount 의최근율은 wrap/reset·256 이상누적모호성을해소할수있는조건에서만계산한다.
