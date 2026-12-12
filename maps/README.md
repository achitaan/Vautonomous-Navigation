# Authoring a map

Copy `circuit.map` to `maps/my_town.map`. Edit it, run `./sim check-map my_town`, then launch with `./sim start --map my_town`. Use lowercase identifiers, numbers, dashes and underscores for filenames. Every map is read at startup. Map coordinates are metres east and north. Positive yaw in radians turns left from east. A line ends at a # comment.

| Directive | Interpretation |
| --- | --- |
| `name West Junction` | Display name, spaces allowed |
| `theme plain` | Plain terrain or `cedar` with the original farm, lake and village |
| `bounds -220 -160 220 160` | Minimum x, minimum y, maximum x, maximum y. Leave at least 5 m around roads. Each dimension can span up to 1600 m. |
| `spawn -100 -81.8 0` | Rear axle x, y and heading. Place on the correct side of a road. |
| `node 100 80` | Add a junction. IDs start at zero in declaration order. |
| `road 0 1 6` | Connect two existing nodes. The signed bend is the maximum offset left in metres. Use 0 for a straight. |
| `oneway 1 2 0` | Add only the forward travel direction |
| `roundabout 0 0 12` | Place a one-way circle at x, y with radius 12 m. Adds four nodes in south, east, north, west order. Connect external roads to these nodes. |
| `goal 24 -81.8 Station Road` | Add a destination. Terminal indices follow file order. Place goals 1.8 m to the right of the centerline. |
| `signal 1` or `stop 1` | Add roadside controls for all approaches to a node |
| `prop barn 40 25 16 10 6 0` | Kind, x, y, width, depth, height, yaw. Other kinds include house, pine, rock, fence, post, barrier, speed30, speed40 and yield. |
| `traffic 4` | Number of circulating cars. Moving and parked cars together can total 12. |
| `loop 0 1 2 3 0` | A closed chain of valid directed links for NPCs. Cars use the loops in sequence. |
| `park 62 9 0` | A parked car at x, y and heading |
| `walk 49 -2` | One pedestrian crosses 12 m north from x, y and returns |
| `closure 28 -76.4 0` | Block a road at x, y and road heading with `--closure` |
| `include cedar` | Load a base layout before adding nodes and roads. Later bounds, theme, spawn and name override the earlier settings. See highlands.map. |

The 3.6 m lanes use right-hand traffic. A road intersection needs a shared node. Geometric crossings alone do not create connectivity. All maps currently use the same analytical elevation surface. The parser checks references, extents and road geometry. Check-map also follows each route with accurate poses and clear observations. It cannot detect every scenery overlap or simulation error. Inspect each in Gazebo before measuring. To add external road data, first convert it to this shared representation. Loading an arbitrary SDF alone gives the planner no lane graph.

To package a portable Gazebo scene, run `python3 apps/map_pack.py highlands build/Highlands.zip`. The ZIP contains a scene with relative mesh references, artwork, signal metadata and source map files. Extract it before opening. Use the full project launcher for active signals, moving cars, localization and the autonomous controller.
