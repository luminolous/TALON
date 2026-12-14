#!/usr/bin/env bash
# Keep colcon, install symlinks and ROS executable paths off /mnt/c.
set -e
repo=$(cd "$(dirname "$0")/.." && pwd)
key=$(printf '%s' "$repo" | sha256sum | cut -c1-12)
workspace="$HOME/.cache/talon/$key"
echo "WSL workspace: $workspace"

mkdir -p "$workspace/src"
rsync -rt --exclude=__pycache__ --exclude=.pytest_cache --exclude='*.egg-info' \
    "$repo/src/" "$workspace/src/"
cd "$workspace"
# CMake otherwise scans every inherited Windows PATH entry over /mnt/c.
PATH=/usr/local/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to talon_bringup
source install/setup.bash

# Isolate each Gazebo session from other worlds on this computer.
export GZ_PARTITION="${GZ_PARTITION:-talon_${key}_$$}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
if [[ "${1:-}" == "--check-control" ]]; then
    results=$(mktemp -d "$workspace/control-results-XXXXXXXX")
    echo "Control tests: $(wslpath -w "$results")"
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    export ROS_DOMAIN_ID=$((20 + $$ % 75))
    colcon test --packages-select talon_control --return-code-on-test-failure \
        --event-handlers console_direct+
    colcon test-result --test-result-base build/talon_control --verbose
    scripts="$(ros2 pkg prefix --share talon_control)/tools"
    python3 "$scripts/stress_test.py" "$results/odom.csv"
    python3 "$scripts/stress_test.py" "$results/fused.csv" --fused
    python3 "$scripts/stress_report.py" --check "$results/odom.csv" "$results/fused.csv"
    for loss in delay gps imu odom all; do
        echo "Sensor test: $loss"
        python3 "$scripts/stress_test.py" "$results/sensor-$loss.csv" --loss "$loss"
    done
    echo "Passed. Results: $(wslpath -w "$results")"
    exit 0
fi
exec ros2 launch talon_bringup sim.launch.py direct_motors:=true "$@"
