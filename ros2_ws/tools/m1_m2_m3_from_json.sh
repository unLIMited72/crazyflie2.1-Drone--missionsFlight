#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
if [[ $# -eq 0 ]]; then echo "Usage: $0 PLANNER_JSON [--fly]"; exit 0; fi
input="$1";shift
exec "$root/tools/m1_m2_from_json.sh" "$input" --m3 "$@"
