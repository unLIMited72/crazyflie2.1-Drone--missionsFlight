
import time
import logging
from threading import Event

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander


# ==========================================
# 1. 기본 설정
# ==========================================

URI = "radio://0/80/2M"

# 이륙 고도
FLIGHT_HEIGHT = 1.00

# 이륙 및 착륙 속도
TAKEOFF_SPEED = 0.15
LANDING_SPEED = 0.10

# 전방 이동
MOVE_DISTANCE = 1.00
MOVE_SPEED = 0.15

# 호버링 시간
INITIAL_HOVER_TIME = 5.0
FINAL_HOVER_TIME = 3.0

logging.basicConfig(level=logging.ERROR)


# ==========================================
# 2. 호버링
# ==========================================

def hover(mc, seconds):
    mc.stop()
    print(f"    호버링 {seconds:.1f}초")
    time.sleep(seconds)


# ==========================================
# 3. 비행 시퀀스
# ==========================================

def run_flight(mc):

    # 초기 호버링
    print("[5] 초기 호버링")
    hover(mc, INITIAL_HOVER_TIME)

    # 전방 1m 이동
    print("[6] 전방 1.00m 이동")
    mc.forward(
        MOVE_DISTANCE,
        velocity=MOVE_SPEED
    )

    # 이동 후 호버링
    print("[7] 최종 호버링")
    hover(mc, FINAL_HOVER_TIME)


# ==========================================
# 4. 메인
# ==========================================

def main():

    cflib.crtp.init_drivers()

    print("[1] Crazyflie 연결 시도")

    with SyncCrazyflie(
        URI,
        cf=Crazyflie(rw_cache="./cache")
    ) as scf:

        print("[2] Crazyflie 연결 성공")

        # Flow Deck 확인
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
            raise RuntimeError(
                "Flow Deck 상태 확인 실패"
            )

        if not flow_state["attached"]:
            raise RuntimeError(
                "Flow Deck v2 미검출"
            )

        print("[3] Flow Deck v2 확인 완료")

        # 모터 ARM
        scf.cf.supervisor.send_arming_request(True)
        time.sleep(1.0)

        mc = MotionCommander(
            scf,
            default_height=FLIGHT_HEIGHT
        )

        try:
            print("[4] 이륙 시작")

            mc.take_off(
                height=FLIGHT_HEIGHT,
                velocity=TAKEOFF_SPEED
            )

            # 비행 시퀀스
            run_flight(mc)

        finally:
            print("[8] 착륙 시작")

            try:
                mc.land(
                    velocity=LANDING_SPEED
                )
            finally:
                scf.cf.commander.send_stop_setpoint()
                scf.cf.supervisor.send_arming_request(False)

        print("[9] 전체 비행 완료")


if __name__ == "__main__":
    main()
