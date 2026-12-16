#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ $# -eq 0 || "$1" == --help ]]; then
  echo "Usage: $0 PROJECT_OR_ROUTE.json [--fly] [--m1-mode direct|markers] [--landing-backend firmware_a|host_pwm] [--policy FILE] [--settings FILE] [-- ROS_ARGS...]"
  echo 'Default: offline preparation. --fly starts the four ROS nodes and real flight.'
  exit 0
fi
input="$(realpath "$1")"; shift
fly=false
m3=false
m1_mode=direct
landing_backend=firmware_a
policy="$root/config/m1_m2_sequence.json"
settings="$root/scenarios/marker0_approach/replanned_20261117/settings.field.json"
while [[ $# -gt 0 ]]; do
 case "$1" in
  --m1-mode) m1_mode="${2:?M1 mode required}";shift 2;;
  --m3) m3=true;shift;;
  --landing-backend) landing_backend="${2:?landing backend required}";shift 2;;
  --fly) fly=true;shift;;
  --policy) policy="$(realpath "$2")";shift 2;;
  --settings) settings="$(realpath "$2")";shift 2;;
  --) shift;break;;
  *) echo "Unknown option: $1" >&2;exit 2;;
 esac
done
case "$landing_backend" in firmware_a|host_pwm) ;; *) echo "Unknown landing backend: $landing_backend" >&2;exit 2;; esac
if ! "$m3" && [[ "$landing_backend" != firmware_a ]]; then echo "--landing-backend requires --m3" >&2;exit 2;fi
mkdir -p "$root/results"
record="$(mktemp -d "$root/results/m1_m2_XXXXXX")"
export PYTHONPATH="$root/src/cf_mission1:$root/src/cf_mission2:$root/src/cf_mission3:$root/src/crazyflie_aruco_drop_test:$root/drone_arena${PYTHONPATH:+:$PYTHONPATH}"
extra=()
if "$m3"; then extra=(--m3 --landing-backend "$landing_backend" --landing-profile "$root/src/crazyflie_aruco_drop_test/config/test_params.yaml"); fi
python3 -m cf_mission2.prepare "$input" --settings "$settings" --policy "$policy" --planner "$root/drone_arena" --output "$record/bundle" --m1-mode "$m1_mode" "${extra[@]}"
if ! "$fly"; then exit 0; fi
for arg in "$@"; do
 case "$arg" in reference:=*|route:=*|settings:=*|enable_flight:=*) echo 'Prepare a new bundle instead of overriding mission files.' >&2;exit 2;; esac
done
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
export ROS_LOG_DIR="$record/ros"
package=cf_mission2;launch=m1_m2.launch.py;extra=()
if "$m3"; then package=cf_mission3;launch=m1_m2_m3.launch.py;extra=(m3_record:="$record/m3.jsonl"); fi
exec python3 "$root/tools/navigation_log.py" --record-dir "$record" -- ros2 launch "$package" "$launch" reference:="$record/bundle/reference.json" route:="$record/bundle/route.json" settings:="$record/bundle/settings.json" enable_flight:=true m1_record:="$record/m1.jsonl" m2_record:="$record/m2.jsonl" io_record:="$record/io.jsonl" "${extra[@]}" "$@"
