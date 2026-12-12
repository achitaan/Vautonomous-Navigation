# Gazebo experiments

The initial farm trial used the first generated version of the native scene. Detailed and recorded used the new terrain artwork and vehicle, the same start and the supervised policy. These are three runs of one route. The recorded run is the source of the accompanying chase-camera MP4. The separate camera was not connected to the car.

To repeat on an idle simulator with no interactive driver connected, run from the project root after setup. This protocol starts a fresh Cedar server. Finish or save an active drive first.

```bash
./sim stop
VD_MAP=cedar build/vd_world >build/world.json
VD_SPECTATOR=1 docker/drive.sh start
./sim trial --video
./sim stop
```

The trial directory under build/gazebo contains the full JSONL telemetry, compact CSV, summary, stereo previews and a 10 Hz video. Timestamp matching rejects missing images. No frame interpolation is used. In the first detailed trial some independent video frames were dropped by the spectator subscription. No stereo frames were lost. Switching the separate spectator node to reliable delivery captured all 113 frames of the recorded trial. Simulation time and wall time differ on software rendering.

The Highlands and Quarry files are six-frame startup checks made with a headless ROS container and a different map each. They verify the first cameras, spawn and motion. Their duration is too short to measure route completion.

The separate `highlands_drive/` folder records a full 65 m Gazebo farm run after the range gate change on Cedar Highlands. Launch `./sim start --map highlands`, issue `start` and wait for automatic pause. The stop reported 1.306 m from the selected destination. Repeated user-interface notifications for the same simulation frame were deduplicated before scoring. This test had no spectator camera.
