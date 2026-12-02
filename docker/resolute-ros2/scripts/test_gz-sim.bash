#!/bin/bash
set -e

source /opt/xbot/setup.sh
source /opt/ros/lyrical/setup.bash
source ~/test_ws/setup.bash

# /opt/xbot/setup.sh does not add lib/python3.X/site-packages (needed for xbot_msgs on newer Python)
export PYTHONPATH=/opt/xbot/lib/python$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')/site-packages:$PYTHONPATH

# Test with legs
xvfb-run -a ros2 launch kyon_gazebo kyon_world.launch arms:=true wheels:=false&
LAUNCH_GAZEBO=$!
sleep 5
xbot2-core -C ~/test_ws/src/iit-kyon-ros-pkg/kyon_config/kyon_basic.yaml &
LAUNCH_XBOT=$!
sleep 5
python3 ~/test_ws/src/iit-kyon-ros-pkg/tests/test_comm_joints.py --arms true --wheels false
LAUNCH_TEST=$!

kill $LAUNCH_GAZEBO
kill $LAUNCH_XBOT
kill $LAUNCH_TEST
wait $LAUNCH_MUJOCO 2>/dev/null || true
wait $LAUNCH_XBOT 2>/dev/null || true
wait $LAUNCH_TEST 2>/dev/null || true
# kill robot_description_publisher if it's still running (it can be left hanging after killing the main process)
pkill -f robot_description_publisher 2>/dev/null || true

# Test with wheels
xvfb-run -a ros2 launch kyon_gazebo kyon_world.launch arms:=true wheels:=true&
LAUNCH_GAZEBO=$!
sleep 5
xbot2-core -C ~/test_ws/src/iit-kyon-ros-pkg/kyon_config/kyon_basic.yaml &
LAUNCH_XBOT=$!
sleep 5
python3 ~/test_ws/src/iit-kyon-ros-pkg/tests/test_comm_joints.py --arms true --wheels true
LAUNCH_TEST=$!

kill $LAUNCH_GAZEBO
kill $LAUNCH_XBOT
kill $LAUNCH_TEST
wait $LAUNCH_MUJOCO 2>/dev/null || true
wait $LAUNCH_XBOT 2>/dev/null || true
wait $LAUNCH_TEST 2>/dev/null || true
# kill robot_description_publisher if it's still running (it can be left hanging after killing the main process)
pkill -f robot_description_publisher 2>/dev/null || true