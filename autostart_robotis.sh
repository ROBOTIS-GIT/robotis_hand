#!/bin/bash

export DISPLAY=:0
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

CONTAINER_NAME=robotis_hand

# This Ubuntu GNOME installation provides Ptyxis, not LXTerminal.
# Keep each terminal open after its ROS command exits so any error is visible.
launch_terminal() {
    local title=$1
    local command=$2

    /usr/bin/ptyxis --new-window --title="$title" -- bash -c "$command; exec bash" &
}

# zenoh
launch_terminal "Zenoh" "docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 run rmw_zenoh_cpp rmw_zenohd'"

# # hx2
# launch_terminal "ROBOTIS HX2" "docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && python3 /root/ros2_ws/src/robotis_hand/hx2_script.py'"

# # hx3
# launch_terminal "ROBOTIS HX3" "docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch robotis_hand_bringup hx3_d11_right.launch.py'"

# # hx4
# launch_terminal "ROBOTIS HX4" "docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch robotis_hand_bringup hx4_d12_right.launch.py'"

# hx5
launch_terminal "ROBOTIS HX5" "docker exec -it $CONTAINER_NAME bash -c 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ros2 launch robotis_hand_bringup hx5_d20_left.launch.py'"
