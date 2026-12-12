# Camera route measurements

Each run starts at the same eastbound spawn with seed 41, traffic enabled, the 960 × 540 stereo rig, the trained native policy, and a 650-frame limit at 10 Hz. The main summary records the original executable before the signal support was shortened. To repeat the protocol on an existing build, use a separate directory.

```sh
node apps/routes.mjs build/new_route_measurements
```

The evaluator consumes driver snapshots and independent road and signal geometry. The command supplies no simulator pose to the driver. Each directory includes SHA-256 hashes of the tested binary, weights, worker scripts and world description. Timing depends on competing CPU jobs.

- `summary.csv` has one row per destination. Progress is the greatest station reached on the initial route, normalized by route length. The final miss is straight-line distance to the named goal. Arrival requires a reported destination stop below 0.05 m/s, a miss of at most 1.5 m and no contact. Clean arrival additionally requires zero red crossings and no sampled road departures.
- `route-*.csv` records true and estimated planar pose, observed signal colors, tracking status, vetoes and deviations. A road departure means the rear axle lay more than 3.65 m from the nearest road centerline, matching the nominal pavement width. This test does not measure whether every tire stayed on the road. The separate 0.9 m offset band uses the planned route.
- `lights-*.json` records the interpolated time that the front bumper crossed a signal mast's transverse line within the matching approach lane. Phase follows the simulator's 24 s schedule. An empty array means no scored crossing. The original four long runs stalled before the first crossing. They share a common approach and do not provide independent coverage of distant intersections.

## Development trials

The following runs used the same weights, seed and frame budget. They were conducted after inspecting the original failures. They do not enter the original five-run summary.

| Directory | Change | Alder Village final miss | Maximum distance to road center | Frames beyond 3.65 m |
| --- | --- | ---: | ---: | ---: |
| `pole_trial` | End the pole at the bottom of the sign housing | 1.648 m | 3.926 m | 3 |
| `turn_trial` | Also shorten the approach and exit trims from 7.6 m to 6.4 m on right turns | 1.960 m | 3.65016 m | 1 |
| `arc_trial` | Keep the 7.6 m trims, change right-turn cubic arm factor from 0.39 to 0.45 | 1.707 m | 3.629 m | 0 |

All three Alder Village trials crossed on green without contact. None passed the 1.5 m arrival check. The two geometry experiments reduced the maximum distance to the nearest road centerline but increased the final miss. The support-only trial also retested Valley Fuel and passed with a final miss of 1.114 m. The other routes were not retested in this experiment.

## Configurable map follow-up

The `map-trials` tag adds the map files, changes the extent and sampling of the CPU renderer's road atlas and includes the lamp housing repair. The full follow-up under `release/` used five Cedar destinations and a 1,000-frame budget. The `association/` trial tested the final additional range gate on Valley Fuel only. Each directory has its own hashes and scoring data. The gate discards signal projections over 40 m away, where a nominal lens spans roughly four pixels in the full-size image. It rejected an early duplicate that continued to indicate an uncertain signal after the near lamp was green.

To measure equivalent conditions in a fresh output directory, run these commands against the corresponding versions.

```sh
VD_FRAMES=1000 VD_JOBS=3 node apps/routes.mjs build/map-trials
VD_DESTINATION=1 VD_FRAMES=500 node apps/routes.mjs build/association
```

The range-gated car crossed on green and stopped with an occupied-corridor override 4.16 m from the requested stop. It failed the arrival test. A valid pose flag indicates a returned estimate. It cannot establish that the estimate remains accurate.

The independent `quarry/` folder contains one additional post-gate drive on the short Quarry straight. To repeat it with the CPU renderer and the Visual-SLAM worker, use

```sh
VD_MAP=circuit VD_DESTINATION=0 VD_FRAMES=240 node apps/routes.mjs build/quarry
```

The car stopped 0.245 m from Brake Pad after 72 m of planned travel. This run does not test a turn.
