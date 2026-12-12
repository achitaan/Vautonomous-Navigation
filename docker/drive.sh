#!/usr/bin/env bash
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SIM=osrf/ros:humble-simulation@sha256:cde946ac0efb6cc679cdc3279fda74939fdef4292b0628abe30ac7c47a494943
DESKTOP=osrf/ros:humble-desktop-full@sha256:1db1e4e941d4f77fab55bcd479158a75273329335e86ec468bff280859e8178c
NAME=vautonomous-cedar
WORK="$ROOT/build/gazebo"
common=(--rm --user "$(id -u):$(id -g)" -e HOME=/ws -e LIBGL_ALWAYS_SOFTWARE=1
    -e VD_LAB="${VD_LAB:-0}" -e VD_SPECTATOR="${VD_SPECTATOR:-0}" -e LP_NUM_THREADS=2 -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=37
    -e IGN_PARTITION=cedar -e GZ_PARTITION=cedar -e IGN_IP=127.0.0.1 -e GZ_IP=127.0.0.1
    -v "$ROOT/integrations:/app:ro" -v "$WORK:/ws" -v "$ROOT/docker:/scripts:ro" -w /ws)
running() {
    [[ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null || true)" = true ]]
}
case "${1:-}" in
    pull)
        docker pull "$DESKTOP"
        ;;
    start|headless)
        if running "$NAME"; then echo 'Already running. Stop before rebuilding the world.' >&2; exit 1; fi
        world=${2:-"$ROOT/build/world.json"}
        mkdir -p "$WORK"
        if [[ ! "$world" -ef "$WORK/active-world.json" ]]; then cp "$world" "$WORK/active-world.json"; fi
        python3 -B "$ROOT/integrations/gazebo/world.py" "$WORK/active-world.json" "$WORK"
        if [[ -S "$WORK/control.sock" ]]; then unlink "$WORK/control.sock"; fi
        if [[ -S "$WORK/drive.sock" ]]; then unlink "$WORK/drive.sock"; fi
        if [[ -d /tmp/.X11-unix ]]; then common+=(-v /tmp/.X11-unix:/tmp/.X11-unix:ro); fi
        image=$DESKTOP
        if [[ "$1" == headless ]]; then image=$SIM; fi
        docker run -d --name "$NAME" "${common[@]}" --shm-size=512m "$image" bash /scripts/serve.sh
        for attempt in {1..120}; do
            if [[ -S "$WORK/drive.sock" && -S "$WORK/control.sock" ]]; then
                echo "Gazebo stereo ready at $WORK/drive.sock"
                exit 0
            fi
            if ! running "$NAME"; then break; fi
            sleep .5
        done
        docker logs --tail 40 "$NAME" >&2 || true
        echo 'Gazebo failed to initialize stereo.' >&2
        exit 1
        ;;
    stop)
        if running "$NAME"; then
            docker stop --timeout 5 "$NAME"
            # With the VFS driver, removing a stopped image layer can take
            # several seconds after docker stop returns. Avoid a name race.
            for attempt in {1..120}; do
                if ! docker inspect "$NAME" >/dev/null 2>&1; then break; fi
                sleep .5
            done
        fi
        if [[ -S "$WORK/drive.sock" ]]; then unlink "$WORK/drive.sock"; fi
        if [[ -S "$WORK/control.sock" ]]; then unlink "$WORK/control.sock"; fi
        ;;
    test-controls)
        docker exec -e ROS_DOMAIN_ID=83 "$NAME" bash -ec 'source /opt/ros/humble/setup.bash; exec python3 -Bu /app/ros2/native_smoke.py'
        ;;
    smoke)
        python3 "$ROOT/integrations/ros2/smoke.py"
        ;;
    ros)
        shift
        docker exec "$NAME" bash -ec 'source /opt/ros/humble/setup.bash; exec ros2 "$@"' bash "$@"
        ;;
    display)
        exec python3 "$ROOT/docker/views.py" display
        ;;
    views|gazebo|rviz)
        if ! running "$NAME"; then echo 'Run docker/drive.sh start first.' >&2; exit 1; fi
        if [[ "$1" != gazebo ]] && ! docker exec "$NAME" test -x /opt/ros/humble/bin/rviz2; then
            echo 'RViz requires the desktop image. Stop and use docker/drive.sh start.' >&2
            exit 1
        fi
        exec python3 "$ROOT/docker/views.py" "$NAME" "$1"
        ;;
    *)
        echo 'Usage: docker/drive.sh pull | start [world.json] | headless [world.json] | smoke | test-controls | views | display | gazebo | rviz | ros <args> | stop' >&2
        exit 2
        ;;
esac
