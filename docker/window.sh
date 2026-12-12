#!/usr/bin/env bash
# Private display authorization lives only on the disposable container.
set -eo pipefail
source /opt/ros/humble/setup.bash
umask 077
export XAUTHORITY=/tmp/cedar.xauth
cat > "$XAUTHORITY"
export IGN_GAZEBO_RESOURCE_PATH=/ws
if [[ "$1" == gazebo ]]; then
    args=(ign gazebo -g --gui-config /app/gazebo/cedar.config)
else
    args=(rviz2 -d /ws/cedar.rviz --ros-args -p use_sim_time:=true)
fi
"${args[@]}" </dev/null >"/ws/$1-view.log" 2>&1 &
pid=$!
sleep 2
if ! kill -0 "$pid" 2>/dev/null; then cat "/ws/$1-view.log"; exit 1; fi
if [[ "$1" == gazebo ]]; then
    # Wait for the camera to exist before asking the GUI to follow the car.
    timeout 15 ign topic -e -t /gui/camera/pose -n 1 >/dev/null || true
    ign service -s /gui/follow --timeout 7000 --reqtype ignition.msgs.StringMsg --reptype ignition.msgs.Boolean --req 'data: "cedar"'
    ign service -s /gui/follow/offset --timeout 5000 --reqtype ignition.msgs.Vector3d --reptype ignition.msgs.Boolean --req 'x: -7, y: -1.8, z: 4.2'
fi
echo "$1 started. See build/gazebo/$1-view.log"
