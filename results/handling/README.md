# Steering and route validation

Run `./sim handling` from the project root for the five Cedar Valley drives or pass selected destination numbers, for example `./sim handling 2 3`. This uses the CPU camera renderer, the external stereo worker, traffic, the learned policy, seed 41 and 960 × 540 images. All drives start from the same pose. Budgets for goals 0–4 are 700, 700, 700, 1,250 and 1,030 exposures at 10 Hz. The longer budgets let Lake Haven and North Lookout finish even with signal waits. The launcher prints the new directory under `build/`. It leaves the archived results intact.

For a physical test, start `./sim lab --destination 2` on Highlands. Press **Start drive** and wait for the final stop. Before resetting or changing the destination, run the following in a second shell.

```sh
python3 -B apps/handling.py score highlands build/last.jsonl build/my-village-run
```

The scorer accepts one autonomous drive. It uses the last publication of a repeated exposure, as the lab republishes the current sample on pause. It rejects gaps in the simulated clock or the Gazebo stereo timestamps. Use the same map as the recording.

## Results

| Drive | Simulated time | Peak lateral error | RMS lateral error | Goal miss | Over edge | Contact |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| Foxglove Farm, CPU | 11.2 s | 0.03 m | 0.01 m | 0.35 m | 0 frames | No |
| Valley Fuel, CPU | 40.2 s | 0.06 m | 0.03 m | 0.42 m | 0 frames | No |
| Alder Village, CPU | 52.0 s | 0.51 m | 0.12 m | 0.44 m | 0 frames | No |
| Lake Haven, CPU | 107.4 s | 0.59 m | 0.14 m | 0.41 m | 0 frames | No |
| North Lookout, CPU | 76.8 s | 0.59 m | 0.14 m | 0.41 m | 0 frames | No |
| Alder Village, Gazebo A | 53.6 s | 1.88 m | 0.53 m | 0.99 m | 0 frames | No |
| Alder Village, Gazebo B | 51.3 s | 0.76 m | 0.18 m | 0.61 m | 0 frames | No |

The arrival rule requires an explicit destination stop, absolute speed under 0.05 m/s, no recorded contact and a rear axle within 1.5 m of the named destination. Peak and RMS lateral error use the rear axle's signed displacement perpendicular to the nearest segment of the recorded path. Overshooting in the direction of the final tangent can give a small lateral error and a large goal miss. The separate road check counts frames more than 3.65 m from the nearest road centerline. Both checks use points on the rear axle. Neither measures the swept vehicle body or guarantees tire clearance.

## Reading the comparisons

- **Farm, Gazebo.** `farm_before.json` rescores the [original inspection run](../gazebo/highlands_inspector/). The `farm_early` capture used the first steering and lane changes. The `farm` run uses the final controller and a single step followed by automatic driving. Peak steering requests were 29.8°, 2.6° and 0.64° respectively. The last run reached the goal with 0.16 m error. All 113 stereo exposures are present. Five browser requests for the independent spectator timed out in that test. The viewer now labels the displayed exposure and the server waits for its exact timestamp while the frame is in the ROS cache window. A separate 114-frame live check reached the goal within 0.11 m, with no recorded contact or browser image errors. The test matched the displayed image to the step and arrival timestamps. The browser can skip intermediate images while the spectator catches up.
- **Alder Village, CPU.** `alder_before` is the previous controller at commit `02a2d9d`. It exhausted the same 700-frame budget after stopping short. Compare it with `alder`. The old trace is retained with the original path.
- **Alder Village, Gazebo.** `alder_gazebo_before` and `alder_gazebo` are successive development drives, both with steering compensation. The second includes the travel correction. The first run predates the traffic yielding change. It was recorded before the final white-edge and exit tests on CPU. The videos use an independent observer camera. The driver sees only forward stereo in Gazebo.
- **Lake Haven, CPU.** `lake_blocked` reached the stop but made contact at the north junction. The updated traffic checks release a stopped pair only when the moving car has a clear predicted path. The driver also retains a nearby confirmed, nearly stopped car for up to 2.5 seconds through a camera gap. Both the traffic behavior and the driver changed. The experiment cannot isolate either effect.

Each folder includes a summary, a per-exposure CSV and gzip-compressed JSONL snapshots. A snapshot with `path_frame: 1` reuses the first exposure's route coordinates. The viewer and scorer resolve this reference. `raw_estimate` records camera odometry in the initial map frame. `estimate` includes registration. `command_steer` is the requested front-wheel angle in radians. For updated Gazebo runs `steering` is the average of two predicted steering joints, based on Fortress 6.18, a 2 ms physics step and a 100 ms control interval. The CPU renderer reports its steering state directly. The pose scorer uses simulator truth independently of the policy.

These are development trials on one seed with known road geometry and paint conventions. They do not estimate general success rates. The 18 ideal-pose checks in `./sim test` exercise routing and steering without the stereo uncertainty, traffic or physical contact model.
