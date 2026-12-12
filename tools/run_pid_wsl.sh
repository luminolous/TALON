#!/usr/bin/env bash
# Keep colcon, install symlinks and ROS executable paths off /mnt/c.
set -e
repo=$(cd "$(dirname "$0")/.." && pwd)
key=$(printf '%s' "$repo" | sha256sum | cut -c1-12)
workspace="$HOME/.cache/robonika/$key"
echo "WSL workspace: $workspace"

mkdir -p "$workspace/src"
rsync -rt --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info' \
    "$repo/src/" "$workspace/src/"
cd "$workspace"
# CMake otherwise scans every inherited Windows PATH entry over /mnt/c.
PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to robonika_bringup
source install/setup.bash

# Isolate each Gazebo session from other worlds on this computer.
export GZ_PARTITION="${GZ_PARTITION:-robonika_${key}_$$}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
exec ros2 launch robonika_bringup sim.launch.py direct_motors:=true "$@"
