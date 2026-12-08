#!/usr/bin/env bash
source "$(dirname "$BASH_SOURCE")/../../scripts/env.sh"
set -e
cd "$(dirname "$0")"
exec ./run_vision.sh --board 11 8 --square-mm 20 "$@"
