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

## Highlands test console

The live run in `highlands_lab/` used the actual ROS cameras and the console's goal, step and start commands. Repeated notifications at the same timestamp were collapsed. The car stopped 0.59 m from Foxglove Farm with 114 valid poses, 0.55 m XY RMSE and no reported contact.

The independent `highlands_fuel/` run had a 450-frame budget. The car stopped on red and resumed at 24.0 s when it saw green. At 44.9 s it was moving at 5.53 m/s with 14.66 m left to the goal. All 450 poses were valid, XY RMSE was 1.90 m and no contact was recorded. This is a timeout. The 100 s CPU trials used a different budget and renderer.

To repeat the signal test on an idle server after saving the current session, run

```bash
./sim stop
VD_MAP=highlands build/vd_world 41 >build/world.json
VD_SPECTATOR=1 docker/drive.sh start
VD_MAP=highlands ./sim trial --destination 1 --frames 450 --video
```

Inspect the printed trial directory. The JSON summary records the world name, destination and score. The trace and compressed snapshots use simulation time and camera timestamps. The two chase ZIP archives hold individual WebP frames extracted from timestamp-matched videos. The console maintains a rolling cache of ten JPEGs for its separate spectator feed.

After `./sim telemetry`, run `python3 tests/telemetry.py` to exercise offline inspection with Python Playwright and Chromium. With a fresh, paused `./sim lab`, `python3 tests/lab.py` drives the simulated car and checks the farm stop, camera selection, replay and CSV export. These tests require the Python Playwright package and a Chromium installation on PATH.
