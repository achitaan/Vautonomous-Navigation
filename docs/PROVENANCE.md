# Provenance

Vautonomous Driving starts a new Git history on main. The independent branch
`archive/robotics-navigation` preserves all 86 commits reachable from
[achitaan/Robotics-Navigation-Simulation at ba34156](https://github.com/achitaan/Robotics-Navigation-Simulation/commit/ba3415625de48cedf394265a0e5ee2124094e926).
The 76 commits through 70c3cba are from WATonomous/wato_asd_training. The next
ten commits contain the January 2025 navigation work. Inspect them with
`git log --reverse --stat 70c3cba..archive/robotics-navigation`. The original
authors, permissions, copyright notices and Apache 2.0 license are preserved
on that branch. Neither building nor running main requires that checkout.

Visual-SLAM is an external dependency. Its original source and weights are
not redistributed. The tested revision is cc9f867680251ceaef0c23be77bff5445381139b.

## Restore the independent history

From a directory without an existing checkout, use the bundle from this delivery.

```sh
git clone --branch main Vautonomous-Driving.bundle Vautonomous-Driving
cd Vautonomous-Driving
git branch archive/robotics-navigation origin/archive/robotics-navigation
git rev-list --count archive/robotics-navigation
git log --oneline main
```

The expected archive count is 86. The histories share no ancestor. The
`experiments-v1` tag records the baseline benchmark sources and
`map-trials` records the configurable map version before the additional
traffic-signal association test. The source ZIP contains only main.
