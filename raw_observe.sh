#!/usr/bin/env bash
set -e

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/foxy/setup.bash
source "$WS/install/setup.bash"

exec ros2 launch raw_observe raw_observe.launch.py