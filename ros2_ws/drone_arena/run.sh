#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export MPLCONFIGDIR="${TMPDIR:-/tmp}/drone-arena-matplotlib"
ARENA_PYTHON="${ARENA_PYTHON:-../.venv/bin/python}"
if [[ ! -x "$ARENA_PYTHON" ]]; then ARENA_PYTHON=python3; fi
exec "$ARENA_PYTHON" -m arena_planner "$@"
