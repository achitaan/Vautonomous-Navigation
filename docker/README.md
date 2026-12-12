# Gazebo Fortress and ROS 2 Humble

The Gazebo backend runs a four-wheel Ackermann model on a generated Cedar Valley
terrain mesh. Two Ogre 2 cameras feed the ROS bridge. The same C++ application
handles perception, route planning, control, traffic, and the browser interface.
No local ROS installation, GPU, Fuel downloads, or legacy workspace is needed.

## Start and test

From the repository root, build the project and configure Visual-SLAM as
described in the main README. Docker must be available in this shell. The
launcher uses pinned Linux amd64 images, Python 3, and software OpenGL.
The default `start` command uses the Humble desktop-full image and keeps
physics, sensor rendering, ROS, and both optional viewers in one container.
For a smaller installation without RViz, use `docker/drive.sh headless` in
place of `start`. The first pull may take several minutes.

```sh
./build/vd_world > build/world.json
docker/drive.sh start build/world.json
docker/drive.sh test-controls
docker/drive.sh ros topic list
docker/drive.sh views
./build/vd_drive --gazebo build/gazebo/drive.sock --control build/gazebo/control.sock --runtime build/ros-run
```

The controls test runs on ROS domain 83 without driving the active car.
For a separate steering and stereo check, run `docker/drive.sh smoke` before
starting the C++ application. It drives a short left turn and resets the car.
Allow one driving client at a time. The headless server stays paused between commands.
Keep the world seed and road closure settings consistent between the generated
JSON and the application. Run `docker/drive.sh stop` before switching worlds.
Use `docker logs -f vautonomous-cedar` to diagnose startup failures.
The views command requires `xdpyinfo` and `xauth` on the display host.

## Native windows

Open the cloud desktop **before starting the server** so Docker can mount the
active X11 socket. In the Docker-enabled shell, run the following command.

```sh
docker/drive.sh views
```

If the shell has no display, the script prints a second command. Run that
command in a terminal on the shared desktop within two minutes. It supplies
the current display authorization to the two viewers using a one-shot,
same-user Unix socket. No change to X11 access control is needed. The desktop
terminal itself needs no Docker access. On a Linux X11 workstation with an
authenticated display and Docker in the same shell, the first command suffices.

Use `docker/drive.sh gazebo` or `docker/drive.sh rviz` to start just one window.
Gazebo follows the car. RViz shows the camera, route, local plan, estimated
pose, occupancy, and landmarks. Both views need a running client to refresh
data. The first RViz frame can take several ticks while ROS discovers the
subscribers. Run `docker/drive.sh stop` to close the simulation and both views.

## Drive in Gazebo and RViz

Use RViz’s **2D Goal Pose** tool to click and drag on the map. The closest of the
named stops becomes the destination. The highlighted stop and route
update while paused. Switch back to **Interact** to click the controls along
the bottom of the map. The **Vehicle tracking** saved view follows the car.
The RViz grid, lane map and navigation overlays use the same map coordinates.

Focus the Gazebo scene for keyboard controls. The key publisher reports
keypresses, so movement expires after 450 ms without repeats. The diagonal
keys let one key repeat while steering and accelerating together.

| Key | Action |
| --- | --- |
| Space / P | Toggle driving or pause immediately |
| M | Toggle manual and autonomous mode |
| W / S or up / down | Forward or reverse in manual mode |
| A / D or left / right | Steer left or right in manual mode |
| Q / E | Drive forward while turning left or right |
| X | Emergency brake |
| N | Advance one frame |
| R or Backspace | Reset to the spawn point and pause |
| 1 through 9 | Select a numbered stop, with further stops available by map |

Gazebo also exposes entity selection, the component inspector, the entity
tree, transform tools and the camera context menu. Moving a model changes
the simulated scene. Reset the drive after repositioning the car. Time is
controlled by the stereo barrier, so the native window has no separate
physics play button.

The `control.sock` stream carries newline-delimited control commands to the
active C++ application and newline-delimited state JSON back to ROS. A steady
timer handles this channel while simulated time is stopped. To bridge an
optional spectator camera, set `VD_SPECTATOR=1` when starting the container.

## Data and timing

The socket accepts one JSON line per command with numeric `speed` in m/s,
`steering` in front-wheel radians, an optional boolean `reset`, and the C++
application's `state` object. The reply starts with
`FRAME <ns> 960 540 <x> <y> <yaw> <speed>\n` followed by the left and right
RGB8 arrays in row-major order. Each array is 1,555,200 bytes. A failed
command returns `ERROR <reason>\n` and closes the connection. Truth pose
in the reply is for the display, traffic and evaluation. Only the application
estimate enters navigation TF.

One command advances 50 physics steps at 2 ms each. The driver waits for
matching left and right exposure timestamps at the exact 100 ms boundary.
The ROS clock remains monotonic through reset. Wall time depends on the CPU,
renderer, and estimator. Closing the client leaves the simulation paused.

| ROS interface | Contents |
| --- | --- |
| `/goal_pose`, `/keyboard/keypress` | RViz PoseStamped destination and Gazebo Qt key codes |
| `/cedar/command`, `/cedar/state` | Driving commands and current application snapshot as String |
| `/cedar/roads`, `/cedar/navigation` | Road geometry, named stops, vehicle and status markers |
| `/cedar/controls` | Interactive marker namespace for RViz buttons |
| `/clock`, `/cmd_vel` | Gazebo time and Ackermann speed / yaw rate |
| `/stereo/{left,right}/image_raw` | 960 × 540 RGB8 pinhole images |
| `/stereo/{left,right}/camera_info` | Rectified calibration, focal length 480 px, baseline 0.4 m |
| `/tf`, `/tf_static` | Estimated map to rear axle, static transforms to optical frames |
| `/slam/odometry`, `/slam/tracking`, `/slam/landmarks` | Estimated pose, tracking state, sparse cloud |
| `/map` | Rolling 340 × 320 m window, occupied endpoints at 0.5 m per cell and other cells unknown |
| `/navigation/route`, `/navigation/plan` | Global route and current planned path |

Traffic actors are kinematic collision models driven by the application's
simulated traffic. The ego car is dynamic. Camera and command data cross
the ROS bridge in one direction each. This backend provides a forward
stereo pair. The software renderer's optional side and rear cameras are
outside this adapter's interface.
