#!/usr/bin/env bash
# Executed inside the pinned ROS Humble container. Paused physics is deliberate.
set -eo pipefail
source /opt/ros/humble/setup.bash
export IGN_GAZEBO_RESOURCE_PATH=/ws
ign gazebo -s --headless-rendering /ws/cedar.sdf &
simulation=$!
spectator=()
if [[ "${VD_SPECTATOR:-0}" == 1 ]]; then
    if [[ "${VD_LAB:-0}" == 1 ]]; then
        python3 -Bu /app/ros2/chase.py &
        observer=$!
    fi
    spectator+=('/gazebo/spectator/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image')
fi
ros2 run ros_gz_bridge parameter_bridge "${spectator[@]}" \
    '/keyboard/keypress@std_msgs/msg/Int32[ignition.msgs.Int32' \
    '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock' \
    /gazebo/{left,right}/'image_raw@sensor_msgs/msg/Image[ignition.msgs.Image' \
    /gazebo/{left,right}/'camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo' \
    '/world/cedar_valley/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V' \
    '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist' \
    '/world/cedar_valley/control@ros_gz_interfaces/srv/ControlWorld' \
    '/world/cedar_valley/set_pose@ros_gz_interfaces/srv/SetEntityPose' &
bridge=$!
trap 'kill -TERM "$simulation" "$bridge" "${driver:-}" "${controls:-}" "${observer:-}" 2>/dev/null || true; wait || true' EXIT
trap 'exit 0' TERM INT
python3 -Bu /app/ros2/native.py --ros-args -p use_sim_time:=true &
controls=$!
python3 -Bu /app/ros2/drive.py --ros-args -p use_sim_time:=true &
driver=$!
wait -n "$simulation" "$bridge" "$driver" "$controls"
