# Source me: picks the nano's address for where the laptop is.
# Already-set NANO_IP / ROS_STATIC_PEERS / JETBOT_SSH_TARGET win.
# Home Wi-Fi (laptop has 192.168.35.x) -> 192.168.35.60, else school 192.168.0.23.
if [ -z "${NANO_IP:-}" ]; then
    if ip -4 addr 2>/dev/null | grep -q 'inet 192\.168\.35\.'; then
        NANO_IP=192.168.35.60
    else
        NANO_IP=192.168.0.23
    fi
fi
export NANO_IP
export ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-$NANO_IP}"
# The ssh alias "ros2" switches to the home IP by itself (Match block in ~/.ssh/config).
export JETBOT_SSH_TARGET="${JETBOT_SSH_TARGET:-ros2}"
