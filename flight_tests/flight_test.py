
import time
import logging
from threading import Event

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander


# ============================================================
# Configuration
# ============================================================

URI = "radio://0/80/2M"

FLIGHT_HEIGHT = 1.30       # m
TAKEOFF_SPEED = 0.15       # m/s
LANDING_SPEED = 0.10       # m/s

FORWARD_DISTANCE = 1.50    # m
FORWARD_SPEED = 0.25       # m/s

HOVER_BEFORE = 3.0         # s
HOVER_AFTER = 3.0          # s

logging.basicConfig(level=logging.ERROR)


def main():
    cflib.crtp.init_drivers()

    print("[1] Crazyflie 연결 시도")

    with SyncCrazyflie(
        URI,
        cf=Crazyflie(rw_cache="./cache")
    ) as scf:

        print("[2] Crazyflie 연결 성공")

        # ====================================================
        # Flow Deck 확인
        # ====================================================

        flow_event = Event()
        flow_state = {"attached": False}

        def flow_callback(name, value):
            flow_state["attached"] = value == "1"
            flow_event.set()

        scf.cf.param.add_update_callback(
            group="deck",
            name="bcFlow2",
            cb=flow_callback
        )

        scf.cf.param.request_param_update("deck.bcFlow2")

        if not flow_event.wait(timeout=5):
            raise RuntimeError("Flow Deck 상태 확인 실패")

        if not flow_state["attached"]:
            raise RuntimeError("Flow Deck v2 미검출")

        print("[3] Flow Deck v2 확인 완료")

        # ====================================================
        # Motor ARM
        # ====================================================

        scf.cf.supervisor.send_arming_request(True)
        time.sleep(1.0)

        print("[4] 모터 ARM 완료")

        mc = MotionCommander(
            scf,
            default_height=FLIGHT_HEIGHT
        )

        try:
            # ================================================
            # 1. Takeoff
            # ================================================

            print("[5] 이륙 시작")

            mc.take_off(
                height=FLIGHT_HEIGHT,
                velocity=TAKEOFF_SPEED
            )

            print("[6] 목표 고도 1.30m 도달 명령 완료")

            # ================================================
            # 2. Hover before forward movement
            # ================================================

            print(
                f"[7] 이륙 후 {HOVER_BEFORE:.1f}초 호버링"
            )

            mc.stop()
            time.sleep(HOVER_BEFORE)

            # ================================================
            # 3. Forward movement
            # ================================================

            print(
                f"[8] 전진 시작: "
                f"{FORWARD_DISTANCE:.2f}m / "
                f"{FORWARD_SPEED:.2f}m/s"
            )

            mc.forward(
                distance_m=FORWARD_DISTANCE,
                velocity=FORWARD_SPEED
            )

            print("[9] 전진 명령 완료")

            # ================================================
            # 4. Hover after forward movement
            # ================================================

            mc.stop()

            print(
                f"[10] 이동 후 {HOVER_AFTER:.1f}초 호버링"
            )

            time.sleep(HOVER_AFTER)

        finally:
            # ================================================
            # 5. Landing
            # ================================================

            print("[11] 착륙 시작")

            try:
                mc.land(
                    velocity=LANDING_SPEED
                )

            finally:
                scf.cf.commander.send_stop_setpoint()
                scf.cf.supervisor.send_arming_request(False)

                print("[12] 모터 DISARM")

        print("[13] 비행 완료")


if __name__ == "__main__":
    main()
