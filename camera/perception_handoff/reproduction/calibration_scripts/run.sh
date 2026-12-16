#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$PROJECT_ROOT"
SCRIPT_DIR="$PROJECT_ROOT/auto_calibration/recalibration_20261116_145655/scripts"
PYTHON_BIN="$PROJECT_ROOT/aideck-gap8-examples/nanocockpit/client/aideck_cpx_streamer/.venv/bin/python"
OUTPUT_DIR="${1:-auto_calibration/repeat_$(date +%Y%m%d_%H%M%S)}"
export MPLCONFIGDIR=/tmp/hm01b0-mpl
if [[ -e "$OUTPUT_DIR/reports/calibration_report.json" ]]; then
  echo 'Completed output exists. Choose a new output directory.' >&2
  exit 1
fi
"$PYTHON_BIN" "$SCRIPT_DIR/scan.py" --input recordings/2026-11-16-14-56-55 --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/scan.py" --input recordings/2026-11-16-14-56-55 --out "$OUTPUT_DIR" --interval .1 --start 210
cp -n "$OUTPUT_DIR/reports/new_detection.json" "$OUTPUT_DIR/reports/new_detection_model_selection.json"
"$PYTHON_BIN" "$SCRIPT_DIR/recalibrate.py" --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/audit.py" --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/scan.py" --input recordings/2026-11-16-14-56-55 --out "$OUTPUT_DIR" --interval 0 --start 393.88977
"$PYTHON_BIN" "$SCRIPT_DIR/expanded_holdout_audit.py" --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/historical_comparison.py" --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/focal_profile.py" --out "$OUTPUT_DIR"
"$PYTHON_BIN" "$SCRIPT_DIR/summarize.py" --out "$OUTPUT_DIR"
