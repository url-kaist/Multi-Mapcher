#!/usr/bin/env bash
set -e

source /opt/ros/noetic/setup.bash
source /opt/multi_mapcher_ws/devel/setup.bash

exec "$@"
