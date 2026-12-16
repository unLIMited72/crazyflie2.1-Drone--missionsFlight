
import csv
import time
import logging
from pathlib import Path
from datetime import datetime
from threading import Event, Lock

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig
from cflib.positioning.motion_commander import MotionCommander


# ============================================================
# Configuration
# ============================================================

URI = "radio://0/80/2M"

FLIGHT_HEIGHT = 0.60       # m
TAKEOFF_SPEED = 0.15       # m/s
LANDING_SPEED = 0.10       # m/s

BASELINE_SEC = 10.0
BOARD_SEC = 10.0
RECOVERY_SEC = 10.0

LOG_PERIOD_MS = 50         # 20 Hz

logging.basicConfig(level=logging.ERROR)

rows = []
rows_lock = Lock()
phase = "INIT"


# ============================================================
# Telemetry callback
# ============================================================

def log_callback(timestamp, data, logconf):
    global phase

    sample = {
        "host_time_ns": time.monotonic_ns(),
        "cf_time_ms": timestamp,
        "phase": phase,
        "ekf_z_m": data["stateEstimate.z"],
        "ekf_vz_mps": data["stateEstimate.vz"],
        "tof_mm": data["range.zrange"],
        "tof_health": data["ddHealth.tofHealth"],
        "ekf_var_z": data["kalman.varZ"],
    }

    with rows_lock:
        rows.append(sample)


def log_error_callback(logconf, message):
    print(f"[LOG ERROR] {logconf.name}: {message}")


# ============================================================
# CSV save
# ============================================================

def save_csv():
    Path("results").mkdir(exist_ok=True)

    filename = datetime.now().strftime(
        "results/tof_board_%Y%m%d_%H%M%S.csv"
    )

    with rows_lock:
        saved_rows = list(rows)

    if not saved_rows:
        print("[WARNING] 저장할 Telemetry 없음")
        return

    with open(
        filename, "w", newline="", encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=saved_rows[0].keys()
        )

        writer.writeheader()
        writer.writerows(saved_rows)

    print(f"\n[CSV] 저장 완료: {filename}")
    print(f"[CSV] 기록된 샘플: {len(saved_rows)}개")


# ============================================================
# Phase timing
# ============================================================

def run_phase(name, duration):
    global phase

    phase = name

    print(f"\n[{name}] {duration:.0f}초 시작")

    start = time.monotonic()

    while True:
        elapsed = time.monotonic() - start
        remaining = duration - elapsed

        if remaining <= 0:
            break

        time.sleep(min(0.1, remaining))

    print(f"[{name}] 완료")


# ============================================================
# Main
# ============================================================

def main():
    global phase

    cflib.crtp.init_drivers()

    try:
        print("[1] Crazyflie 연결 시도")

        with SyncCrazyflie(
            URI,
            cf=Crazyflie(rw_cache="./cache")
        ) as scf:

            print("[2] Crazyflie 연결 성공")

            # ------------------------------------------------
            # Flow Deck verification
            # ------------------------------------------------

            flow_event = Event()
            flow_state = {"attached": False}

            def flow_callback(name, value):
                flow_state["attached"] = str(value) == "1"
                flow_event.set()

            scf.cf.param.add_update_callback(
                group="deck",
                name="bcFlow2",
                cb=flow_callback
            )

            scf.cf.param.request_param_update(
                "deck.bcFlow2"
            )

            if not flow_event.wait(timeout=5):
                raise RuntimeError(
                    "Flow Deck 상태 확인 시간 초과"
                )

            if not flow_state["attached"]:
                raise RuntimeError(
                    "Flow Deck v2 미검출"
                )

            print("[3] Flow Deck v2 확인 완료")

            # ------------------------------------------------
            # Telemetry log
            # ------------------------------------------------

            logconf = LogConfig(
                name="ToFBoardTest",
                period_in_ms=LOG_PERIOD_MS
            )

            logconf.add_variable(
                "stateEstimate.z", "float"
            )
            logconf.add_variable(
                "stateEstimate.vz", "float"
            )
            logconf.add_variable(
                "range.zrange", "uint16_t"
            )
            logconf.add_variable(
                "ddHealth.tofHealth", "uint32_t"
            )
            logconf.add_variable(
                "kalman.varZ", "float"
            )

            logconf.data_received_cb.add_callback(
                log_callback
            )

            logconf.error_cb.add_callback(
                log_error_callback
            )

            scf.cf.log.add_config(logconf)

            if not logconf.valid:
                raise RuntimeError(
                    "Telemetry LogConfig 생성 실패"
                )

            logconf.start()

            print("[4] Telemetry 기록 시작 (20Hz)")

            # ------------------------------------------------
            # Motion Commander
            # ------------------------------------------------

            mc = MotionCommander(
                scf,
                default_height=FLIGHT_HEIGHT
            )

            flight_started = False

            try:
                phase = "ARMING"

                print("[5] 모터 ARM")
                scf.cf.supervisor.send_arming_request(True)

                time.sleep(1.0)

                # --------------------------------------------
                # Takeoff
                # --------------------------------------------

                phase = "TAKEOFF"

                print(
                    f"[6] 이륙 시작: "
                    f"{FLIGHT_HEIGHT:.2f}m"
                )

                # Set flag before takeoff so that an
                # exception during takeoff still triggers
                # a landing attempt.
                flight_started = True

                mc.take_off(
                    height=FLIGHT_HEIGHT,
                    velocity=TAKEOFF_SPEED
                )

                print("[7] 목표 높이 도달")

                # --------------------------------------------
                # Hover for total 30 seconds
                # --------------------------------------------

                run_phase(
                    "BASELINE",
                    BASELINE_SEC
                )

                run_phase(
                    "BOARD",
                    BOARD_SEC
                )

                run_phase(
                    "RECOVERY",
                    RECOVERY_SEC
                )

                print("\n[8] 30초 호버링 완료")

            finally:

                # --------------------------------------------
                # Landing
                # --------------------------------------------

                phase = "LANDING"

                if flight_started:
                    print("[9] 착륙 시작")

                    try:
                        mc.land(
                            velocity=LANDING_SPEED
                        )
                    except Exception as exc:
                        print(
                            f"[LANDING ERROR] {exc}"
                        )

                # --------------------------------------------
                # Cleanup
                # --------------------------------------------

                try:
                    scf.cf.commander.send_stop_setpoint()
                finally:
                    scf.cf.supervisor.send_arming_request(False)

                try:
                    logconf.stop()
                except Exception as exc:
                    print(f"[LOG STOP ERROR] {exc}")

                phase = "DONE"

            print("[10] 비행 완료")

    finally:
        save_csv()


if __name__ == "__main__":
    main()
