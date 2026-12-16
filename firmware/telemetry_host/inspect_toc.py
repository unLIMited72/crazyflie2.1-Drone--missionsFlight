
import csv
import logging
from pathlib import Path

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = "radio://0/80/2M"

CATEGORIES = {
    "POSITION": [
        "stateEstimate.x",
        "stateEstimate.y",
        "stateEstimate.z",
    ],
    "VELOCITY_WORLD": [
        "stateEstimate.vx",
        "stateEstimate.vy",
        "stateEstimate.vz",
    ],
    "QUATERNION": [
        "stateEstimate.qx",
        "stateEstimate.qy",
        "stateEstimate.qz",
        "stateEstimate.qw",
    ],
    "ANGULAR_RATE": [
        "gyro.x",
        "gyro.y",
        "gyro.z",
    ],
    "TOF": [
        "range.zrange",
    ],
    "OPTICAL_FLOW": [
        "motion.deltaX",
        "motion.deltaY",
        "motion.squal",
        "motion.outlierCount",
    ],
    "EKF": [
        "kalman.stateX",
        "kalman.stateY",
        "kalman.stateZ",
        "kalman.statePX",
        "kalman.statePY",
        "kalman.statePZ",
        "kalman.varX",
        "kalman.varY",
        "kalman.varZ",
    ],
    "BATTERY": [
        "pm.vbat",
        "pm.batteryLevel",
    ],
    "SUPERVISOR": [
        "supervisor.info",
    ],
    "COMPRESSED_STATE": [
        "stateEstimateZ.x",
        "stateEstimateZ.y",
        "stateEstimateZ.z",
        "stateEstimateZ.vx",
        "stateEstimateZ.vy",
        "stateEstimateZ.vz",
        "stateEstimateZ.quat",
    ],
    "CUSTOM_HEALTH": [
        "ddHealth.flowValid",
        "ddHealth.flowAccepted",
        "ddHealth.tofValid",
        "ddHealth.ekfHealthy",
        "ddHealth.ekfResetCnt",
        "ddHealth.bootId",
    ],
}


def main():
    logging.basicConfig(level=logging.ERROR)
    cflib.crtp.init_drivers()

    output_dir = Path("results")
    output_dir.mkdir(exist_ok=True)

    print(f"[1] Connecting: {URI}")

    with SyncCrazyflie(
        URI,
        cf=Crazyflie(rw_cache="./cache"),
    ) as scf:

        print("[2] Connected")
        print("[3] Reading Log TOC")

        toc = scf.cf.log.toc.toc
        rows = []

        for group in sorted(toc):
            for name in sorted(toc[group]):
                element = toc[group][name]

                rows.append({
                    "group": group,
                    "name": name,
                    "full_name": f"{group}.{name}",
                    "type_id": str(
                        getattr(element, "ctype_id", "")
                    ),
                    "type": str(
                        getattr(element, "ctype", "")
                    ),
                })

        csv_path = output_dir / "all_log_variables.csv"

        with csv_path.open(
            "w", newline="", encoding="utf-8"
        ) as f:

            writer = csv.DictWriter(
                f, fieldnames=rows[0].keys()
            ) if rows else None

            if writer:
                writer.writeheader()
                writer.writerows(rows)

        available = {
            row["full_name"] for row in rows
        }

        print(f"\nTotal variables: {len(rows)}")
        print(f"Saved: {csv_path}")

        report = []

        for category, variables in CATEGORIES.items():
            report.append(f"\n[{category}]")

            for variable in variables:
                found = variable in available
                status = "OK" if found else "MISSING"
                report.append(
                    f"{status:8s} {variable}"
                )

        result = "\n".join(report)
        print(result)

        report_path = output_dir / "required_check.txt"
        report_path.write_text(
            result + "\n", encoding="utf-8"
        )

        print("\n[4] Completed. No motor commands sent.")


if __name__ == "__main__":
    main()
