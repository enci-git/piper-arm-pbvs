#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$BASH_SOURCE")/env.sh"
python3 -m venv "$PIPER_WS_DIR/pbvs_sim/.venv"
"$PIPER_WS_DIR/pbvs_sim/.venv/bin/python" -m pip install -r "$PIPER_PROJECT_ROOT/requirements/runtime.txt"
python3 -m pip install --user piper_sdk==0.6.2
