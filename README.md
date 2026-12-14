# Vautonomous Driving

A stereo-vision car simulator for **Gazebo Fortress, ROS 2 Humble and RViz**. Pick a destination in RViz, watch the car in Gazebo and inspect what it sees as it drives. Maps, traffic, vehicle dynamics, perception, policy training, routing and driving decisions live in this independent project. Visual-SLAM remains a separate, read-only dependency.

![A recorded Gazebo frame on the Cedar Valley farm road](docs/cedar.jpg)

## Reinforcement learning

Run `./sim rl setup` once, then `./sim rl test`, `./sim rl train` and `./sim rl evaluate`. The [Gymnasium guide](learning/rl/README.md) covers steering, joint speed and steering, and stereo observations.

Choose **Results → RL steering** in the viewer to compare paired trials. **Inspect RL steering → Pathfinding** opens the native CPU replay at a turn. To drive with the archived policy after simulator setup, run `./sim drive --cpu --destination 2 --rl-steering results/rl/steering.txt`. Pure pursuit remains the default. Both controllers reached 51 of 54 goals in ideal-sensor tests with traffic. Learned steering made more corrections and lost accuracy on the straight stereo test.

## Live test console

Run `./sim lab` after setup, then open the local address ending in `/lab` printed by the launcher in the **cloud desktop** browser. The default map is Cedar Highlands. The command starts Gazebo Fortress, ROS 2 Humble, the stereo estimator, the C++ controller and a loopback web server. The server presents Gazebo camera frames, measured poses and the driver's world model. The browser does no driving simulation.

1. Choose a destination from the title menu. Start with **Foxglove Farm** for a 65 m run or **Valley Fuel** for a traffic light. Press **Start drive**. Try **Pause**, **Step**, **Brake** or **Reset**. Changing destinations pauses the car. Reset returns to the start and keeps the destination.
2. Choose **Chase camera**, **Left camera**, **Right camera**, **Depth preview** or **World model**. The chase view shows the frame number of the image on screen, matched by Gazebo timestamp. The number turns amber if the image trails the telemetry by more than one frame. Stereo previews show the latest available images. Only the stereo pair feeds the estimator. The map compares the measured path with the raw stereo estimate and the position used for driving. Click a chart title to change its signal.
3. **Save replay** pauses and copies the recent telemetry into the tab. **Export CSV** downloads the samples. The console keeps up to 3,600 samples in memory. The complete drive log and world are in `build/last.jsonl` and `build/last.jsonl.world`. Copy those files before the next launch. Recorded video requires a separate trial with `--video`.
4. To see the native windows too, run `docker/drive.sh views` in a second shell, or launch with `./sim lab --desktop`. To switch maps, run `./sim stop` and then `./sim lab --map circuit` or `./sim lab --map cedar`. Maps are loaded from the same files used by the native simulator.

### Check the steering

Open **Results → Compare steering** to see the car approach Foxglove Farm in Gazebo. Move the cursor through the last second. The previous controller requested almost 30° of steering on a straight road. The updated run peaked at 0.64°. **Compare turns** opens the CPU camera drives through the roundabout, **Inspect Gazebo drive** shows the same destination in the physical simulator and **Compare junctions** opens the earlier Lake Haven contact alongside the updated drive.

- **Cross-track error** measures the signed distance from the simulated rear axle to the route, positive to the left. **Lane offset** in the decision inputs is the driver's estimate. The car can believe it is centered while the measured path drifts.
- **Steering request** is the controller output. **Modeled rack angle** estimates how fast the Fortress joints respond to the steering command. The model uses command history. The dashboard does not read the wheel encoders.
- **Visual SLAM** shows the raw camera position alongside the corrected map position, paint matches, travel correction and heading correction. Open **Pathfinding** to inspect lateral choices or the route itself.

Run `./sim handling 2` after setup to repeat the Alder Village camera test. Omit the index for all five destinations. See [steering measurements](results/handling/README.md) for the protocol and limitations.

### Inspect a decision

The default driver loads a decision forest trained locally during setup. The 13 trees use 18 measured features to vote on a maneuver. The winning trees also suggest a speed. Training used 16,791 labeled situations from 70 simulated expert drives and 20 drives by an initial model with expert feedback. The model stays fixed while driving. The [training notes](learning/README.md) describe the labels and fitting procedure.

Choose **Results → Inspect Gazebo drive** to see frame 241 of the Alder Village recording. At 24.0 s the light turned green. Nine trees voted to cruise and four voted for caution. The winners suggested 28.8 km/h, and the corner speed limit reduced that to 19.1 km/h. **Pathfinding** shows the route the controller followed. Dijkstra finds the route on a known road network, and the steering controller follows the lane geometry independently of the vote. [Follow the calculation from camera observation to steering request](learning/README.md#how-the-car-handled-a-green-light).

Choose **Results → Inspect braking** to open frame 104 of the Highlands decision trace. This replay includes the actual observations and controller outputs, including the final 12 speed interventions. The same four panels update during a live test.

- **Decisions** shows the requested maneuver, votes across 13 trees, requested speed and final command. Expand the input list for the 18 feature values and split counts along the winning branches. These counts describe which values were tested. They do not measure causal importance.
- **Perception** centers on the estimated pose. Orange samples show occupied areas, light blue points show sampled landmarks, and purple dashes extrapolate the measured velocity for five seconds. Each track includes its age and detection count. The overview map shows reference positions separately for evaluation.
- **Visual SLAM** shows keypoints, inliers, stereo depth support, estimated heading, speed and horizontal error. The live left camera marks inliers. The external Visual-SLAM checkout stays unchanged.
- **Pathfinding** shows the global Dijkstra route, local arc, steering target, and the scores and clearance for eligible in-lane positions. Excluded candidates receive no score. The ring marks the preview on the route. Near the stop, the controller projects the final tangent forward for steering while braking to the actual goal.

Older runs show only the data available at recording time. To compare the original and updated tracker, open **Results → Stereo vision → Compare tracks**. The single oncoming-car test had 19 frames with duplicate tracks originally and zero with the updated association rules. Both detected the car in 140 of 164 frames.

**Run library** contains 92 recordings including two startup checks, earlier failures and the steering tests. Compare two traces by elapsed simulation time, jump to decision changes and inspect individual frames. The recordings with chase footage are labeled Recorded drive, Signal trial and Village drive. Other recordings show logged positions with available measurements. **Results** separates the 120 synthetic policy tests, camera trials and perception checks. See [the experiment notes](results/gazebo/README.md) for protocols.

For offline inspection, `./sim telemetry` builds `build/telemetry/Vautonomous-Telemetry.html` with the data and fonts embedded. Open that file in a browser or serve its directory locally. **Import log** accepts one JSONL drive and its optional `.world` file selected together. For multi-episode files it opens the final episode. New imports stay in the tab. The chart clock is simulated time. Frame time includes wall-clock processing and may include initialization for the first frame.

## Drive in the prepared cloud environment

Open the shared Linux desktop first. From the Docker-enabled shell run

```bash
cd /workspace/Vautonomous-Driving
./sim start --map highlands
```

If the controller is already running, use its open windows. Otherwise leave the command running. If prompted for the display, paste the single command it shows into a terminal on the desktop. In this cloud the Docker and desktop shells can be separate.

1. Use **2D Goal Pose** in RViz. Click and drag near a named destination. The route snaps to that stop. The default is Foxglove Farm, a 65 m introduction.
2. In Gazebo press **Space** to drive. Use **N** for a single step, **X** for emergency braking, **R** to reset and **M** for manual control. In manual mode use **W/S** for forward and reverse, **A/D** to steer, **Q/E** to turn while driving forward. Release to brake. RViz also has clickable controls with its Interact tool.
3. Inspect estimated pose, landmarks, occupancy, global route and local plan in RViz. In the launcher terminal, commands include `start`, `pause`, `step`, `goal 1`, `auto`, `manual`, `reset`, `stop` and `quit`. Terminal goals are zero-based. Quit disconnects the car. `./sim stop` also closes the simulator.

The car waits for each stereo exposure. Time advances by 0.1 s per step. Software rendering on the cloud CPU took roughly 0.5–0.7 s per step on our native farm runs. Use the CPU renderer for faster iteration. See [native launch, keys and ROS topics](docker/README.md).

## Maps

![Road graphs for the three maps](docs/maps.png)

| Launch name | Terrain | Road centerline | Goals | Useful tests |
| --- | --- | --- | --- | --- |
| `highlands` | 900 × 680 m | 7.09 km | 10 | Outer circuit, 973 m trip, long straights |
| `cedar` | 380 × 340 m | 1.23 km | 5 | Farm, traffic lights, roundabout, grades |
| `circuit` | 370 × 310 m | 0.98 km | 3 | Independent spawn, braking and repeated laps |

The compact valley is the command-line default for reproducibility. Stop the running simulator before changing maps. A new map is a text file in [maps/](maps/README.md). No engine rebuild is needed to change the layout.

```bash
./sim maps
./sim check-map highlands
./sim stop
./sim start --map circuit --destination 1
./sim export highlands
```

An export contains the Gazebo SDF, generated meshes, active world JSON and signal coordinates. Regenerate in the intended directory if moving it, as exported mesh references are absolute. The full launcher supplies interactive control and traffic.

## Install in another Linux workspace

Use a C++20 compiler, CMake 3.20+, Make, Python 3.12 with venv and pip, Node 22.12+ with npm, and a working Docker installation. The pinned ROS images target Linux amd64. Native graphics use a local X11 display with xauth and xdpyinfo. Headless camera tests do not require X11. LaTeX with latexmk and Matplotlib rebuild the paper. FFmpeg is only needed for the optional recording.

Restore this project's main branch and provide the sibling [Visual-SLAM](https://github.com/achitaan/Visual-SLAM) checkout at revision `cc9f867680251ceaef0c23be77bff5445381139b`. Set `VSLAM_ROOT` for another location. The adapter uses its existing .venv or a separately specified `VSLAM_PYTHON`. If needed the setup creates a local environment under build/ using the external lockfile. It never edits estimator source.

```bash
./sim setup
./sim test
./docker/drive.sh pull
./sim start --map highlands
```

Setup builds C++ and the optional dashboard and fits the policy. A missing CMake executable is installed inside build/. Use `./sim build` after edits, `./sim train` to refit and `./sim help` for flags. Set `VD_JOBS=2` to limit compilation parallelism. To restore the archive branch from the supplied Git bundle, see [provenance](docs/PROVENANCE.md).

## Alternative workflows

Run one driver at a time. The dashboard binds to loopback on port 3000 unless PORT is set. It offers Chase, Cockpit, Orbit, Aerial and Model views, the decision log and stereo images. Its 3D observer and actor positions are for display. The Model view shows the estimated car and camera-derived observations.

| Command | Effect |
| --- | --- |
| `./sim start --map cedar --web` | Run native Gazebo, RViz and the optional dashboard |
| `./sim drive --gazebo --destination 0` | Run headless Gazebo with automatic driving |
| `./sim start --cpu --map highlands` | Run the browser with the independent CPU renderer, without Docker |
| `./sim drive --cpu --expert --empty` | Use the deterministic expert without other road users |
| `./sim start --cpu --closure --destination 1` | Add barriers to the eastern road |
| `./sim replay` | Play back the previous drive from build/last.jsonl with its matching world file |
| `./sim evaluate` | Compare learned and expert decisions with synthetic observations |
| `./sim vision` | Run fixed stereo sequences, traffic and a blank-frame test |
| `./sim benchmark` | Run 30 short camera drives and 20 paired comparisons |
| `VD_FRAMES=1000 ./sim routes` | Stress-test all five Cedar destinations with real estimator feedback |
| `./sim handling [GOAL ...]` | Measure arrival, lateral error, contacts and road clearance with the CPU stereo renderer |
| `./sim paper` | Regenerate the figures and [technical report](paper/Vautonomous-Driving.pdf) |

For the optional Chromium integration test, launch `./sim start --cpu --map highlands` and run `python3 tests/web.py` from a separate terminal with Python Playwright installed. It takes over the test car. Replays use the recorded states and route. Image previews are live only.

## How it works

- A native C++20 program owns the episode clock. The driver uses the road map, one starting pose, camera observations and its prior commands. No lidar stream, live simulation pose, NPC list or signal schedule goes to the driving policy.
- [Stereo perception](integrations/visual_slam/README.md) calls the existing Python SharedSlam via a socket and transforms camera motion to the rear axle. C++ associates signs and road users, maintains a 60 m rolling grid and projects tracked motion for five seconds. The CPU backend provides three supplemental side and rear views. The native driver uses forward stereo.
- [Camera alignment](core/perception/registration.cpp) corrects small errors using lane paint, a confirmed close red lamp at rest and a bounded speed prediction between valid camera poses. All tracks, landmarks and detections move into the same map frame. The estimator stays separate.
- [Route planning](core/driving/route.cpp) searches directed right-hand lanes and joins them with tangent-continuous cubic curves. Changing the destination during a turn preserves the remaining connector when the car is already committed. A local planner checks in-lane offsets and can exclude a blocked link. A rules-based expert supplies labels for a 13-tree [imitation policy](learning/README.md). The controller combines the maneuver and requested speed with supervisory constraints and pure-pursuit steering. An optional policy trained with episodic rewards can replace pure pursuit. All weights stay fixed in the live simulator.
- A separate scorer uses simulation state to measure contacts, position error and progress. Sampled overlaps cover traffic and barriers. Scenery meshes, every legal right-of-way interaction and continuous collision time are outside that score.

## Evidence and limits

On seed 41, the updated CPU driver reached all five Cedar Valley goals with traffic, without detected contact or any rear-axle samples beyond the road threshold. A Gazebo development run to Alder Village stopped 0.61 m from the goal. It predates the last two roundabout changes. All 18 map-goal checks passed with accurate poses. The route tests also cover 276 legal transitions and 180 restarts near turns. [Handling results](results/handling/README.md) separate the full camera drives from these geometry checks. The initial 30/30 camera benchmark covers one short approach. The eight archived Gazebo farm drives span several controller versions on Cedar Valley and Highlands. All stopped within 1.47 m of the goal. The independent Quarry camera drive stopped within 0.25 m of Brake Pad. Longer camera trips exposed localization drift, stalled decisions and lane departures. A lamp housing fix and a range gate address two specific causes of stalled signals. Read the [paper](paper/Vautonomous-Driving.pdf) and [route traces](results/routes/README.md) for measured failures, timeouts and development runs. This is a simulation research project. Do not connect its commands to real vehicles.

Run `python3 tests/evidence.py` to recompute frame counts, trajectory errors, contacts and completion checks from the archived CSV traces. For current Gazebo trial recording instructions, see [native experiment notes](results/gazebo/README.md).
