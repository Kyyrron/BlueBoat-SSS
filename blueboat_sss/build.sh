#!/bin/bash

# Stop if fails
set -e

cd ~/ros2_ws/
colcon build

source env.sh
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

cd src/BlueBoat-SideScanSonar/BlueBoat-SSS/blueboat_sss
python3 -m blueboat_gcs.main