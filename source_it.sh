#!/bin/bash
echo "Setup enviroment"
SCRIPT_DIR=$(dirname "$(readlink -f "$0")")

source /opt/ros/foxy/setup.bash
source $SCRIPT_DIR/install/setup.bash

