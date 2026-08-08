#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source /opt/multi_mapcher_ws/install/setup.bash

exec "$@"
