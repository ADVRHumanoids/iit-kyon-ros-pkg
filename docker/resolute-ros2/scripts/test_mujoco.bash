#!/bin/bash
set -e

source ~/env/bin/activate
source /opt/xbot/setup.sh
source /opt/ros/lyrical/setup.bash
source ~/test_ws/setup.bash

# /opt/xbot/setup.sh does not add lib/python3.X/site-packages (needed for xbot_msgs on newer Python)
export PYTHONPATH=/opt/xbot/lib/python$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')/site-packages:$PYTHONPATH

TEST_DIR=~/test_ws/src/iit-kyon-ros-pkg
PIDS=()

# Each background process runs in its own session (setsid), so its pid is also
# its process group id and we can signal the whole tree (Xvfb, xbot2_mujoco, ...)
start_bg() {
    setsid "$@" &
    PIDS+=($!)
}

stop_all() {
    local pid
    for pid in "${PIDS[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    sleep 2
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
    PIDS=()
    # leftovers that may have escaped the process groups
    pkill -f robot_description_publisher 2>/dev/null || true
    pkill -f xbot2_mujoco 2>/dev/null || true
    pkill -f xbot2-core 2>/dev/null || true
    sleep 1
}
trap stop_all EXIT

run_test() {
    local wheels=$1
    echo "=== MuJoCo test: arms=true wheels=$wheels ==="
    start_bg xvfb-run -a ros2 launch kyon_mujoco kyon_world.launch arms:=true wheels:=$wheels
    sleep 5
    start_bg xbot2-core -C $TEST_DIR/kyon_config/kyon_basic.yaml --hw mj
    sleep 5
    local rc=0
    python3 $TEST_DIR/tests/test_comm_joints.py --arms true --wheels $wheels || rc=$?
    stop_all
    return $rc
}

run_test false
run_test true
