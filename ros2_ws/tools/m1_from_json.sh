#!/usr/bin/env bash
# Usage: m1_from_json.sh REFERENCE.json [--policy FILE] [--settings FILE] [--fly] [-- ROS_ARGS...]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
usage() {
  echo "Usage: $0 REFERENCE.json|yaml [--policy FILE] [--settings FILE] [--fly] [-- ROS_ARGS...]"
  echo "Default: offline preparation and checks. --fly sends real ARM/takeoff/flight/landing commands."
}
if [ "$#" -eq 0 ]; then usage >&2; exit 2; fi
if [ "$1" = --help ] || [ "$1" = -h ]; then usage; exit 0; fi
source_file="$(realpath "$1")"
shift
fly=false
prepare_args=()
while [ "$#" -gt 0 ]; do
  case "$1" in
    --fly) fly=true; shift;;
    --policy|--settings)
      if [ "$#" -lt 2 ]; then usage >&2; exit 2; fi
      prepare_args+=("$1" "$(realpath "$2")"); shift 2;;
    --) shift; break;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2;;
  esac
done
if ! "$fly" && [ "$#" -gt 0 ]; then
  echo "ROS arguments require --fly." >&2; exit 2
fi
mkdir -p "$root/results"
run_dir="$(mktemp -d "$root/results/m1_prepared_XXXXXX")"
bundle="$run_dir/bundle"
"$root/tools/prepare_m1_sequence" "$source_file" --output-dir "$bundle" "${prepare_args[@]}"
"$root/tools/check_m1_sequence" "$bundle"
printf 'Prepared bundle: %s\n' "$bundle"
if "$fly"; then
  exec "$root/tools/fly_m1_sequence" "$bundle" "$@"
fi
