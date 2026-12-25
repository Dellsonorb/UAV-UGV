#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source "$HOME/p450_experiment/devel/setup.bash"
exec python3 "$PWD/map_v1/run.py" "$@"
