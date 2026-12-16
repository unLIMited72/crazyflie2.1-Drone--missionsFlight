#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 QT_QPA_PLATFORM=offscreen MPLCONFIGDIR="${TMPDIR:-/tmp}/drone-arena-matplotlib"
ARENA_PYTHON="${ARENA_PYTHON:-../.venv/bin/python}"
if [[ ! -x "$ARENA_PYTHON" ]]; then ARENA_PYTHON=python3; fi
"$ARENA_PYTHON" -m pytest -v --junitxml=outputs/test_results.xml "$@" | tee outputs/test_results.log
