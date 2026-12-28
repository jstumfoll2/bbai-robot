#!/bin/bash
# Board: start autonomous mode (board.launch). Run by bbai-robot.service at boot, or by hand.
# Extra roslaunch args come from BBAI_ARGS in /etc/default/bbai-robot, e.g. BBAI_ARGS="targets:=[dog,kid]"
source /opt/ros/melodic/setup.bash
for ws in melodic-catkin-ws teleop_ws chase_ws; do
  [ -f ~/$ws/devel/setup.bash ] && source ~/$ws/devel/setup.bash --extend
done
export ROS_MASTER_URI=http://localhost:11311
# This board's own address. Set ROS_IP in /etc/default/bbai-robot to fix it; otherwise use the
# address on the default route (Wi-Fi), not the USB gadget ones, waiting up to 60 s at boot.
own_ip() {
  local dev
  dev=$(ip -4 route show default | sed -n 's/.* dev \([^ ]*\).*/\1/p' | grep -v '^usb' | head -n 1)
  [ -n "$dev" ] && ip -4 -o addr show dev "$dev" scope global | awk '{split($4, a, "/"); print a[1]; exit}'
}
for _ in $(seq 1 30); do
  [ -n "$ROS_IP" ] && break
  ROS_IP=$(own_ip)
  [ -n "$ROS_IP" ] || sleep 2
done
[ -n "$ROS_IP" ] || { echo "robot_start.sh: no network address found; set ROS_IP in /etc/default/bbai-robot" >&2; exit 1; }
export ROS_IP
exec roslaunch bbai_autonomy board.launch $BBAI_ARGS "$@"
