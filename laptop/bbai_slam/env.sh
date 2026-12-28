# Point this shell at the ROS master on the BeagleBone AI (laptop or server VM)
source /opt/ros/noetic/setup.bash
[ -f ~/noetic-catkin-ws/devel/setup.bash ] && source ~/noetic-catkin-ws/devel/setup.bash
# the board's address: BBAI_BOARD_IP from the environment, or board.env next to this file
_bbai_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
[ -z "$BBAI_BOARD_IP" ] && [ -f "$_bbai_dir/board.env" ] && source "$_bbai_dir/board.env"
if [ -z "$BBAI_BOARD_IP" ]; then
  echo "env.sh: board address not set. Copy $_bbai_dir/board.env.example to board.env and set BBAI_BOARD_IP." >&2
  return 1
fi
export BBAI_BOARD_IP
export ROS_MASTER_URI=http://$BBAI_BOARD_IP:11311
# this machine's address on the route to the board, so the same file works on any machine
export ROS_IP=$(ip route get "$BBAI_BOARD_IP" | sed -n 's/.* src \([0-9.]*\).*/\1/p')
