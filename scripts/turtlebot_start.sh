#!/usr/bin/env bash
# TurtleBot launch + marker start in one command (asks the TurtleBot password once).
#   ./scripts/turtlebot_start.sh            Ctrl+C stops both

HOST=${TURTLEBOT_HOST:-test@192.168.0.187}
CTL=/tmp/tb-ctl
here=$(cd "$(dirname "$0")/.." && pwd)
ssh -o ControlMaster=auto -o ControlPath=$CTL -o ControlPersist=4h -fN "$HOST" || exit 1
ssh -o ControlPath=$CTL "$HOST" 'source /opt/ros/jazzy/setup.bash; source ~/turtlebot3_ws/install/setup.bash;
  export ROS_DOMAIN_ID=99 TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-03 PATH="$HOME/.local/bin:$PATH" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS=192.168.0.249;
  exec ros2 launch "$HOME/team_project3_ros/robot/src/waffle_pi.launch.py"' > "$here/captures/turtlebot_launch.log" 2>&1 &
launch=$!
stop() {
  ssh -o ControlPath=$CTL "$HOST" 'pkill -INT -f "[w]affle_pi.launch.py"' 2>/dev/null
  wait $launch 2>/dev/null
  echo "TurtleBot launch stopped (log: captures/turtlebot_launch.log)"
}
trap stop EXIT
trap 'kill $marker 2>/dev/null; exit 130' INT TERM
echo "TurtleBot launch started (log: captures/turtlebot_launch.log)"
source /opt/ros/jazzy/setup.bash
python3 -u "$here/scripts/turtlebot_marker_pose.py" --init &
marker=$!
# If the launch fails (it ends on its own), stop waiting and show why
while kill -0 $marker 2>/dev/null; do
  if ! kill -0 $launch 2>/dev/null; then
    kill $marker 2>/dev/null
    echo "TurtleBot launch ended. Last lines of captures/turtlebot_launch.log:"
    tail -5 "$here/captures/turtlebot_launch.log"
    break
  fi
  sleep 1
done
wait $marker 2>/dev/null
