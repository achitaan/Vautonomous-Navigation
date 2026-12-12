# Stereo worker and camera evaluation

`vd::Vision` starts the external Visual-SLAM Python interpreter using a private
Unix stream socket. The child exits on EOF. Start the C++ executable at the
repository root, or set `VD_SLAM_WORKER` to the absolute path of
`integrations/visual_slam/worker.py`. The normal launch uses a sibling
`../Visual-SLAM` checkout and its `.venv/bin/python`. The recorded run used
revision `cc9f867680251ceaef0c23be77bff5445381139b`, Python 3.12.14, OpenCV
5.0.0, NumPy 2.5.3, SciPy 1.18.1 and GCC 14.2.0. The adapter imports the
external `src/shared_slam.py` with bytecode writes disabled.

## Data boundary

- The parent sends rectified RGB8 left and right frames. Side and rear RGB8
  views are optional. Every request has a consecutive sequence number.
  The C++ caller must supply increasing simulation timestamps and explicitly
  reset the estimator before restarting a trajectory.
- The stereo worker halves both dimensions, converts to grayscale and calls
  `SharedSlam.process` with the pair and index. It uses 500 SIFT features,
  96 disparities and the supported stereo depth policy. The online configuration
  disables loop closure and bundle adjustment to avoid invalidating previously
  fused grid cells. Long trajectories can drift.
- The response includes the 4 by 4 camera-to-initial-camera matrix, tracking
  status, inlier counts, disparity in pixels, and a sample of sparse landmarks.
  For a 960 by 540 source pair the estimator uses focal length 240 px and
  baseline 0.40 m. Depth in meters is 96 divided by disparity. The near blind
  region, the unmatched border and invalid samples supply no free-space evidence.
- The starting pose registers the map once. Transforming the camera motion back
  to the rear axle includes the left camera's 2.5 m forward, 0.20 m left and
  1.25 m upward lever arm. Tracking loss returns an invalid observation with no
  new geometry. A transport fault raises an exception.
- C++ examines image components and printed glyphs for the valley's visual
  vocabulary. Stereo range and apparent size constrain detections. Three
  additional 320 by 180 cameras support track handoff. Only accepted stereo
  surfaces update a 60 m square, 10 cm rolling grid. Dynamic silhouettes are
  excluded from static hits. Unrefreshed occupancy expires after 4 s. Set
  `VD_NO_MEMORY=1` for a single-exposure grid with a one-hit threshold. This
  leaves the visual estimator's landmark history and the object tracker intact.
- When a runtime directory is provided, the worker publishes JPEG camera and
  disparity previews via atomic renames. Black in the depth preview means
  invalid disparity. Smaller distances use warmer colors. The control path
  never reads the JPEGs.

## Reproduce from the repository root

Use a separate directory to keep the recorded CSVs intact.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 2 --target vd_vision_tests vd_controls_tests vd_vision_benchmark
SLAM=../Visual-SLAM
PY="$SLAM/.venv/bin/python"
OUT=build/vision-replay
mkdir -p "$OUT"
unset VD_NO_MEMORY
build/vd_vision_tests "$PY" "$SLAM" "$OUT/previews"
build/vd_controls_tests > "$OUT/controls.csv"
for mode in clear traffic dropout; do
  build/vd_vision_benchmark "$PY" "$SLAM" "$OUT/${mode}960.csv" 960 "$mode"
done
build/vd_vision_benchmark "$PY" "$SLAM" "$OUT/clear640.csv" 640 clear
python3 integrations/visual_slam/summarize.py "$OUT"
```

`results/vision/` stores the recorded traces. Each replay starts a fresh worker.
The scripted vehicle traverses 65 m at a nominal 4 m/s with no steering. The last
sample uses a half step. In the traffic case one oncoming car travels at the
same speed in the opposite lane. The dropout case blanks both front images at
zero-based frame 80. All runs use the CPU renderer, seed 41 and all five views.
The deterministic driver's commands are logged in shadow mode and never affect
the replay. Ground truth enters only rendering and scoring.

`lane_cells` counts exported static obstacle samples within a 2.16 m wide strip
extending 25 m ahead. `car_error` is the smallest planar center error among
reported car tracks, or -1 if no comparison is available. It does not penalize
duplicate tracks. `premature_halts` counts zero-speed shadow commands on valid
frames before frame 155. Latencies exclude preview encoding. The reducer omits
the first exposure for steady-state timing, uses the nearest-rank 95th
percentile and computes horizontal position RMSE over valid frames with no
post hoc alignment. These tests do not establish real-world driving performance.
