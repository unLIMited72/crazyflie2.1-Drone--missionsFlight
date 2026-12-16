#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
sha256sum --quiet -c SHA256SUMS
cd firmware
export PYTHONDONTWRITEBYTECODE=1
python3 tools/dynamic_drone/host/dd_telemetry_selftest.py
python3 tools/dynamic_drone/tests/validate_elf.py
python3 tools/tof_guard/tests/run_native.py
python3 tools/tof_guard/tests/validate_compatibility.py
health_test=$(mktemp /tmp/telemetry-baseline-health.XXXXXX)
trap 'rm -f "$health_test"' EXIT
cc -std=c11 -Wall -Wextra -Wno-unused-variable \
  -Itools/dynamic_drone/tests/stubs -Isrc/modules/interface \
  tools/dynamic_drone/tests/test_health.c -o "$health_test"
"$health_test"
