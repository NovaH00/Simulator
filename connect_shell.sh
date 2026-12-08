#!/usr/bin/env bash
set -euo pipefail

CONTAINER_NAME="bfmc-sim"

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
  echo "Container '$CONTAINER_NAME' is not running. Start it first with ./run_simulator.sh." >&2
  exit 1
fi

exec docker exec -it "$CONTAINER_NAME" bash -c \
  "exec bash --rcfile <(cat ~/.bashrc 2>/dev/null; [ -f /sim_ws/devel/setup.bash ] && echo 'source /sim_ws/devel/setup.bash')"
