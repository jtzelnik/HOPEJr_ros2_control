# arm_env.sh - set up a PC terminal to talk to the arm on the Pi.
#
#     source ~/HOPEJr_ros2_control/tools/arm_env.sh
#
# Use "source", not "bash": source changes THIS terminal, while bash would change a
# temporary one and throw it away. Closing the terminal undoes everything.
# control.launch.xml and monitor.launch.xml don't need this. Other ros2 commands and tools do.

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp      # the library that carries ROS messages, same as the Pi
export ROS_DOMAIN_ID=42                         # the ROS channel, same as the Pi
export ROS_STATIC_PEERS=192.168.78.47           # the Pi's address. Edit it here if it changes
export FASTDDS_BUILTIN_TRANSPORTS="UDPv4?max_msg_size=1400B"    # small packets

# BASH_SOURCE is this file's own path. dirname takes the folder part, and /.. goes up one level,
# so this finds the workspace wherever you keep it.
source "$(dirname "${BASH_SOURCE[0]}")/../install/setup.bash"

ros2 daemon stop > /dev/null 2>&1               # restart ROS's background helper with these settings
echo "Ready to talk to the arm at $ROS_STATIC_PEERS on channel $ROS_DOMAIN_ID."
