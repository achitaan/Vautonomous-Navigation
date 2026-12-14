# Learning tactical decisions from a driving expert

The native C++20 experiment uses a 10 Hz bicycle model and procedurally generated observations. It can run without a camera renderer, Python, Gazebo or a GPU. The same driver accepts camera observations in the main application. The synthetic scores measure behavior with accurate poses and simplified traffic.

## Reproduce the experiment

From the repository root, with a C++20 compiler and CMake 3.20 or newer, run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target vd_train vd_driving_tests -j2
unset VD_NO_PREDICTION
build/vd_train train build/policy.bin
build/vd_driving_tests build/policy.bin
build/vd_train evaluate build/policy.bin results/policy
cp build/training.json results/policy/training.json
VD_NO_PREDICTION=1 build/vd_train evaluate build/policy.bin results/policy/no_prediction
```

The driving tests include an ideal-pose check on all five Cedar Valley destinations without traffic or signs. Passing the optional model path runs that check with both policies. The model and training log are regenerated locally. The model uses a checked, versioned text format despite its filename extension. With GCC 14.2 and libstdc++ on Linux, the measured model SHA-256 was `3b6a8e7cbef3a517324c069edc54a803f9021b6514c5921a213addc5127887b7`. Standard library sampling and partitioning may vary between implementations.

The application accepts `--policy build/policy.bin` to choose imitation. Omitting that argument selects the deterministic expert. Supplying corrupt or missing weights aborts model loading. Set `VD_NO_PREDICTION=1` only for the ablation. It suppresses the driver's future actor samples while retaining current track estimates. It does not disable the visual tracker's association or filtering.

## What the model learns

A rule-based driver selects a maneuver and a speed in m/s by considering road curvature, sight distance, a lead car, predicted conflicts, controls and the remaining route. The 18 named inputs live in `core/driving/policy.hpp`. They include distances to controls, sign uncertainty, stopped time, lane offset and visual confidence. They exclude absolute pose, seed, actor ID and clock time. A distance of 60 m marks a missing or distant constraint.

1. The generator drives 70 expert episodes with seeds 100–169. It records each valid observation and the expert's maneuver and speed before supervision.
2. Thirteen bootstrapped trees fit the demonstrations. Each node tests random thresholds on up to ten varying attributes. The criterion combines speed squared error with nine times weighted maneuver Gini impurity. Maximum depth is 12. The minimum leaf count is three when splitting.
3. The first clone drives 20 episodes with seeds 200–219 under the same supervisor. The expert labels all valid states encountered, including disagreements and recoveries. This is one round of dataset aggregation (DAgger).
4. A second forest fits all 16,791 labels. Fit seeds are 107 and 108. The majority maneuver wins. Its supporting trees supply the mean target speed. The reported confidence is the winning vote fraction. It is uncalibrated.

The final model has seven maneuver labels. A wait command forces zero target speed. The tactical model does not steer, change lanes, or learn from rewards. A separate [reinforcement learning environment](rl/README.md) trains steering from episode returns.

## How the car handled a green light

Open **Results → Inspect Gazebo drive** in the telemetry viewer. [Frame 241 of the Alder Village drive](../results/handling/alder_gazebo/trace.csv) shows the car stationary at a light that turned green at 24.0 seconds. The [full recording](../results/handling/alder_gazebo/snapshots.jsonl.gz) contains the inputs and votes.

1. The route placed the next junction 14.1 m ahead. The cameras supported 27.3 m of visibility. The driver had no active red-light constraint and no tracked vehicle ahead.
2. The [decision forest](../core/driving/policy.cpp) voted nine to cruise and four for caution. The nine winning trees proposed an average of 8.0 m/s (28.8 km/h). None of their decision paths tested curvature on this frame. The expert reference in the viewer is a separate comparison.
3. The [speed supervisor](../core/driving/driver.cpp) checked the upcoming bend independently. The route curvature was about 0.1062 per metre. To limit lateral acceleration to 3 m/s², it capped speed at `sqrt(3 / 0.1062)`, about 5.315 m/s (19.1 km/h). This is the target speed. It takes time to accelerate from rest.
4. The [route planner](../core/driving/route.cpp) had already chosen the lane. The steering controller aimed 2.8 m ahead on the straight approach and requested a front-wheel angle of 0.44°. The sharper part of the bend was still ahead.

The same trained weights remain in use when the destination changes. The planner recalculates the route on the selected map, and each new stereo pair updates the observations feeding the next decision.

## Motion and safety

The planner offsets two-way road centerlines into right-hand lanes, respects one-way links, projects start and goal onto lanes, and searches a directed graph with Dijkstra's algorithm. Cubic connectors smooth turns. Repeated barrier detections can remove a blocked downstream link while a forward alternative remains reachable. A car already committed to a blocked link waits.

The local controller considers offsets of 0, ±0.35 and ±0.60 m inside the 3.6 m lane. It scores available distance, centering and movement from the last choice. Junctions, sharp bends, nearby tracked traffic and short remaining routes restrict this choice. The visual interface supplies no authority to cross a centerline, so a complete blockage never triggers a pass in opposing traffic. Rear-axle pure pursuit converts the selected path into a front-wheel steering angle, limited to 0.52 rad and 1 rad/s.

The driver receives downsampled hits from the visual 10 cm occupancy map. It retains recent cells for 0.6 s and projects tracked objects at 0.25 s intervals for five seconds with constant velocity. Speed constraints cover stopping distance, visibility, lead clearance, curve speed, inferred speed limits, signals and arrival. The stop-sign dwell target is 1.5 s. At a red lamp, the nominal bumper gap is 4.6 m to preserve camera visibility. Lost pose, non-increasing time, missing depth and frame gaps above 0.5 s command a stop. A missed sign, unobserved cross traffic or abrupt change of actor motion can still produce unsafe behavior. The simulator does not certify traffic-law compliance.

## Files and scoring

- `build/demonstrations.csv` records source, seed, scenario, frame, 18 inputs, expert labels, raw proposal, supervised target and intervention flag. Invalid camera frames are excluded from fitting.
- `build/training.json` records split boundaries, label counts and fitting seeds.
- `results/policy/episodes.csv` has one row per policy and test seed. `summary.json` pools the rows. The `no_prediction/` subdirectory repeats the protocol with the same frozen model.
- `learning/experiments.tex` reports the paired measurements for the paper.

Thirty held-out seeds 3000–3029 cover ten scenario families three times each. A separate development run used 1000–1029. A seed changes segment length, bend amplitude, actor timing, visible range and related scenario parameters. The task families repeat across splits. Each episode lasts at most 450 frames. The cases include a temporary barrier, one second of observation loss and a reduced sight range. The latter simulates limited visibility as a scalar distance in the observation.

Success requires reaching within 0.65 m at less than 0.12 m/s. Failure includes any sampled actor contact, lane-center error over 0.9 m, running red, missing one continuous second below 0.13 m/s in the last 2.5 m before a stop line, or exceeding the simulated speed cap by over 0.05 m/s. Crossing encounters use sampled rectangle-to-disc contact. There is no independent fine-grained right-of-way evaluator. Blank clearance cells mean there was no measured actor. Trajectories use a 2.4 m wheelbase, maximum acceleration 2.5 m/s² and braking 5 m/s².

An intervention event starts on a false-to-true change of the supervisor flag. It may be an ordinary speed reduction or a response to invalid input. The comparison includes both total affected frames and contiguous events per kilometer. Agreement and speed mean absolute error compare raw proposals with shadow expert labels on each driver's own valid observations. The expert's self-agreement is one by construction. Wilson intervals use episodes as the unit of analysis. Repeated task templates and only three seeds per family limit generalization.

With five-second projections, both drivers passed 30/30 episodes. Removing future samples caused a pedestrian collision for both on seed 3025. The clone also timed out on yield seed 3016. The ablation changes the input distribution of the clone trained with prediction enabled. These measurements cannot establish performance with real image errors, occlusion or an unprotected policy.
