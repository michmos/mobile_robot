#!/bin/bash
# Starts a Zenoh router on the laptop that connects to the router on the Pi.
# Keep it running while ROS 2 tools (RViz, ros2 CLI) run with
# RMW_IMPLEMENTATION=rmw_zenoh_cpp.
# Usage: zenoh_router_laptop.sh <pi-host>   e.g. somePi.local or a reserved IP
# (an ssh config alias does not resolve here).

set -euo pipefail

ROS_SETUP=/opt/ros/kilted/setup.bash
PORT=7447

if [ $# -ne 1 ]; then
  echo "Usage: $0 <pi-host>   e.g. $0 somePi.local" >&2
  exit 1
fi
PI_HOST=$1

if ! getent hosts "$PI_HOST" >/dev/null; then
  echo "WARNING: $PI_HOST does not resolve (getent hosts $PI_HOST), the router keeps retrying" >&2
fi

# setup.bash reads unset variables
set +u
# shellcheck source=/dev/null
source "$ROS_SETUP"
set -u

export ZENOH_CONFIG_OVERRIDE="connect/endpoints=[\"tcp/$PI_HOST:$PORT\"]"
exec ros2 run rmw_zenoh_cpp rmw_zenohd
