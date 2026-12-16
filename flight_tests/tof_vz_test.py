
import csv
import time
import math
import logging
from pathlib import Path
from datetime import datetime
from threading import Event, Lock

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig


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

CONTROL_HZ = 20
CONTROL_PERIOD = 1.0 / CONTROL_HZ

LOG_PERIOD_MS = 50         # 20 Hz

LANDING_FINAL_HEIGHT = 0.08

logging.basicConfig(level=logging.ERROR)

rows = []
rows_lock = Lock()

phase = "INIT"
phase_lock = Lock()

link_lost = Event()
log_failed = Event()


# ============================================================
# Phase
# ============================================================

def set_phase(name):
    global phase
    with phase_lock:
        phase = name
    print(f"\n[PHASE] {name}")


def get_phase():
    with phase_lock:
        return phase


# ============================================================
# ToF Health
# ============================================================

def decode_tof_health(word):
    word = int(word)

    return {
        "age_ms": word & 0xFFFF,
        "status": (word >> 16) & 0xFF,
        "valid": bool(word & (1 << 24)),
        "ever_valid": bool(word & (1 << 25)),
        "api_error": bool(word & (1 << 26)),
    }


# ============================================================
# Telemetry
# ============================================================

def log_callback(timestamp, data, logconf):

    health = decode_tof_health(
        data["ddHealth.tofHealth"]
    )

    sample = {
        "host_time_ns": time.monotonic_ns(),
        "cf_time_ms": timestamp,
        "phase": get_phase(),

        "ekf_z_m": data["stateEstimate.z"],
        "ekf_vz_mps": data["stateEstimate.vz"],

        "tof_mm": data["range.zrange"],
        "tof_valid": int(health["valid"]),
        "tof_age_ms": health["age_ms"],
        "tof_status": health["status"],
        "tof_api_error": int(health["api_error"]),

        "ekf_var_z": data["kalman.varZ"],
    }

    with rows_lock:
        rows.append(sample)


def log_error_callback(logconf, message):
    print(f"[LOG ERROR] {message}")
    log_failed.set()


def disconnected_callback(uri):
    print("[ERROR] Radio connection lost:", uri)
    link_lost.set()


# ============================================================
# CSV
# ============================================================

def save_csv():

    Path("results").mkdir(exist_ok=True)

    filename = datetime.now().strftime(
        "results/tof_vz_hover_%Y%m%d_%H%M%S.csv"
    )

    with rows_lock:
        data = list(rows)

    if not data:
        print("[WARNING] No telemetry received")
        return

    with open(
        filename,
        "w",
        newline="",
        encoding="utf-8"
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=data[0].keys()
        )

        writer.writeheader()
        writer.writerows(data)

    print(f"\n[CSV] Saved: {filename}")
    print(f"[CSV] Samples: {len(data)}")


# ============================================================
# Connection checks
# ============================================================

def check_connection():

    if link_lost.is_set():
        raise RuntimeError("Radio connection lost")

    if log_failed.is_set():
        raise RuntimeError("Telemetry logging failed")


# ============================================================
# Control functions
# ============================================================

def send_hover(cf, height):

    cf.commander.send_hover_setpoint(
        0.0,     # Body Vx
        0.0,     # Body Vy
        0.0,     # Yaw rate
        height   # Target distance
    )


def send_vz_hover(cf):

    cf.commander.send_velocity_world_setpoint(
        0.0,     # World Vx
        0.0,     # World Vy
        0.0,     # World Vz
        0.0      # Yaw rate
    )


# ============================================================
# Takeoff
# ============================================================

def takeoff(cf):

    set_phase("TAKEOFF")

    print(f"[TAKEOFF] Target = {FLIGHT_HEIGHT:.2f} m")

    # Gradually increase height command.
    # Start from 0.10 m to avoid a zero-height command.

    start_height = 0.10
    duration = (
        FLIGHT_HEIGHT - start_height
    ) / TAKEOFF_SPEED

    start = time.monotonic()

    while True:

        check_connection()

        elapsed = time.monotonic() - start

        target = min(
            FLIGHT_HEIGHT,
            start_height + TAKEOFF_SPEED * elapsed
        )

        send_hover(cf, target)

        if elapsed >= duration:
            break

        time.sleep(CONTROL_PERIOD)

    # Short stabilization period
    hold_start = time.monotonic()

    while time.monotonic() - hold_start < 1.0:
        check_connection()
        send_hover(cf, FLIGHT_HEIGHT)
        time.sleep(CONTROL_PERIOD)

    print("[TAKEOFF] Completed")


# ============================================================
# Vz = 0 Hover
# ============================================================

def velocity_hover_phase(cf, name, duration):

    set_phase(name)

    print(
        f"[{name}] Vx=0 Vy=0 Vz=0, "
        f"{duration:.0f} seconds"
    )

    start = time.monotonic()
    next_send = start

    while time.monotonic() - start < duration:

        check_connection()

        # Actual World velocity command
        send_vz_hover(cf)

        next_send += CONTROL_PERIOD
        delay = next_send - time.monotonic()

        if delay > 0:
            time.sleep(delay)
        else:
            next_send = time.monotonic()

    print(f"[{name}] Completed")


# ============================================================
# Landing
# ============================================================

def land(cf):

    set_phase("LANDING")

    print("[LANDING] Start")

    # Board must be removed before landing.
    # Height-command landing assumes the original floor
    # is visible to the downward sensor.

    duration = (
        FLIGHT_HEIGHT - LANDING_FINAL_HEIGHT
    ) / LANDING_SPEED

    start = time.monotonic()

    while True:

        check_connection()

        elapsed = time.monotonic() - start

        target = max(
            LANDING_FINAL_HEIGHT,
            FLIGHT_HEIGHT - LANDING_SPEED * elapsed
        )

        send_hover(cf, target)

        if elapsed >= duration:
            break

        time.sleep(CONTROL_PERIOD)

    # Brief final low-height command
    end_time = time.monotonic() + 0.5

    while time.monotonic() < end_time:
        check_connection()
        send_hover(cf, LANDING_FINAL_HEIGHT)
        time.sleep(CONTROL_PERIOD)

    print("[LANDING] Descent command completed")


# ============================================================
# Main
# ============================================================

def main():

    cflib.crtp.init_drivers()

    logconf = None
    armed = False
    flight_started = False

    try:

        print("[1] Connecting Crazyflie")

        with SyncCrazyflie(
            URI,
            cf=Crazyflie(rw_cache="./cache")
        ) as scf:

            cf = scf.cf

            cf.disconnected.add_callback(
                disconnected_callback
            )

            print("[2] Connected")

            # --------------------------------------------
            # Verify Flow Deck
            # --------------------------------------------

            flow_event = Event()
            flow_state = {"attached": False}

            def flow_callback(name, value):
                flow_state["attached"] = str(value) == "1"
                flow_event.set()

            cf.param.add_update_callback(
                group="deck",
                name="bcFlow2",
                cb=flow_callback
            )

            cf.param.request_param_update(
                "deck.bcFlow2"
            )

            if not flow_event.wait(5):
                raise RuntimeError(
                    "Flow Deck verification timeout"
                )

            if not flow_state["attached"]:
                raise RuntimeError(
                    "Flow Deck v2 not detected"
                )

            print("[3] Flow Deck v2 detected")

            # --------------------------------------------
            # Telemetry configuration
            # --------------------------------------------

            logconf = LogConfig(
                name="ToFVzTest",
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

            cf.log.add_config(logconf)

            if not logconf.valid:
                raise RuntimeError(
                    "Invalid LogConfig"
                )

            logconf.start()

            print("[4] Telemetry started at 20 Hz")

            try:

                # ----------------------------------------
                # Arming
                # ----------------------------------------

                set_phase("ARMING")

                cf.supervisor.send_arming_request(True)
                armed = True

                time.sleep(1.0)

                check_connection()

                # ----------------------------------------
                # Takeoff using height setpoint
                # ----------------------------------------

                flight_started = True
                takeoff(cf)

                # ----------------------------------------
                # Switch to World velocity mode
                # ----------------------------------------

                print(
                    "\n[CONTROL] Switching "
                    "Hover Z -> World Vz"
                )

                velocity_hover_phase(
                    cf,
                    "BASELINE",
                    BASELINE_SEC
                )

                velocity_hover_phase(
                    cf,
                    "BOARD",
                    BOARD_SEC
                )

                velocity_hover_phase(
                    cf,
                    "RECOVERY",
                    RECOVERY_SEC
                )

                print("\n[5] 30-second Vz hover completed")

            finally:

                # ----------------------------------------
                # Landing and cleanup
                # ----------------------------------------

                if flight_started and not link_lost.is_set():

                    try:
                        land(cf)
                    except Exception as exc:
                        print("[LANDING ERROR]", exc)

                # STOP is appropriate only when
                # the vehicle is safely on the ground.
                # This example has no independent
                # touchdown sensor.

                if armed:
                    print("[6] Disarming")
                    try:
                        cf.commander.send_stop_setpoint()
                        cf.supervisor.send_arming_request(False)
                    except Exception as exc:
                        print("[DISARM ERROR]", exc)

                if logconf is not None:
                    try:
                        logconf.stop()
                    except Exception as exc:
                        print("[LOG STOP ERROR]", exc)

                set_phase("DONE")

    finally:
        save_csv()


if __name__ == "__main__":
    main()
