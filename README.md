# Edges Academy Navigation and Data Replay

A ROS 2 Jazzy project for navigating a simulated robot through the Edges Academy, recording its odometry, and replaying the recorded route in Turtlesim. A PyQt5 desktop dashboard monitors the live run.

![Qt dashboard during a live navigation run](docs/navigation-dashboard.png)

## Demo recordings

[Watch the demonstrations and read the portfolio case study](https://yoyo-2311.github.io/portfolio/navigation-replay.html#project-videos).

- [SLAM mapping — 60-second highlight](screen_records/01-slam-mapping.mp4)
- [Nav2 navigation and live Qt dashboard — 60-second highlight](screen_records/02-navigation.mp4)
- [Recorded path in Turtlesim — 60-second highlight](screen_records/03-turtlesim-replay.mp4)

## Packages

| Package | Responsibility |
| --- | --- |
| `academy_robot_description` | Xacro robot, LiDAR, Gazebo drive plugin, world and meshes |
| `academy_robot_bringup` | Simulation, bridge, map, SLAM Toolbox, Nav2 and RViz launches |
| `path_recorder` | Periodic odometry samples and recording services |
| `turtlesim_replay` | CSV loading, start-time filtering and pose-feedback follower |
| `navigation_dashboard` | ROS telemetry, Qt window, map, charts and exports |

```text
src/
  academy_robot_description/   urdf, worlds, models
  academy_robot_bringup/       launch, config, maps, rviz
  path_recorder/              recorder and recording launch
  turtlesim_replay/           follower and replay launch
  navigation_dashboard/       telemetry, map view, Qt window
docs/                         live dashboard screenshot
tools/                        map generator
academy_slam_try1.yaml        map built with SLAM Toolbox
academy_slam_try1.pgm         occupancy image for the SLAM map
my_maps_slam_try1_test.csv    recorded run on the SLAM map
path.csv                      default replay sample
path.xlsx                     Excel copy of the default replay sample
screen_records/              demo recordings
```

```mermaid
flowchart LR
    G[Gazebo Harmonic] <-->|ros_gz_bridge| N[Nav2 and AMCL]
    G -->|odometry via bridge| R[Path recorder]
    R --> C[path.csv]
    C --> P[Turtlesim replay]
    P -->|velocity| T[Turtlesim]
    T -->|pose| P
    G -->|velocity and odometry via bridge| D[Qt telemetry node]
    N -->|map, plan, goal state and TF| D
    D <-->|recording services| R
    D -->|Qt timer and nonblocking ROS callbacks| W[Map, plots and recording controls]
```

## Build

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, rosdep and colcon. From the workspace root, run:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The package manifests declare dependencies, including Nav2, SLAM Toolbox, the ROS–Gazebo bridge, PyQt5, Matplotlib and NumPy. Run GUI commands from a desktop terminal. Use the system Python that Jazzy is installed against.

## Navigate and record

```bash
ros2 launch academy_robot_bringup navigation.launch.py csv:="$PWD/navigation_run.csv"
```

1. Wait for Nav2 to become active in RViz. AMCL starts with the configured Gazebo spawn pose. Use **2D Pose Estimate** to reinitialize localization when needed.
2. Click **Start recording** in the Qt window. This starts a new CSV and replaces any previous file at the chosen path. To preserve a run, launch with a different `csv` path.
3. Set a **Nav2 Goal** on free space in RViz. The dashboard shows the goal from the published goal pose when available, or from the end of the current global plan. Wait at least five simulated seconds after starting the recorder before setting the goal so the replay includes the start of the motion.
4. Click **Stop recording** before closing the launch. The CSV uses the instructor’s columns `t_sec`, `x_m`, `y_m`, `yaw_rad`. Time is measured from the first recorded odometry sample, and X and Y are in the odometry frame.

The dashboard opens with the launch. Use the map toolbar to pan, zoom or reset the view. Pause the plots independently of path recording, change the rolling window, or export the visible telemetry and plot image. `Clear history` clears the plotted history and travelled trace. The dashboard alone can be started with:

```bash
ros2 run navigation_dashboard dashboard --ros-args -p use_sim_time:=true
```

### Send a goal from the dashboard

Turn off map pan and zoom, click **Choose goal on map**, and select a free cell. Check the coordinates, enter the final heading in degrees measured from the map's positive X axis, and confirm. The dashboard requires a current localized pose and rejects cells outside the map, unknown cells and occupied cells. Nav2 plans the route and reports the remaining distance and result. **Cancel goal** cancels the goal sent by this dashboard. Goals sent from RViz are monitored by the dashboard.

Use `dashboard:=false` to launch without Qt. Nav2 starts in separate processes by default. Start or stop recording from a sourced terminal with:

```bash
ros2 service call /path_recorder/set_recording std_srvs/srv/SetBool '{data: true}'
ros2 service call /path_recorder/set_recording std_srvs/srv/SetBool '{data: false}'
```

The recorder samples at 10 Hz by default. Use the `sample_hz` node parameter to change the rate. The optional `min_dist` parameter reproduces the starter’s position filter when set to a positive distance in meters. Its default of `0.0` keeps samples while the robot is stationary or turning in place. `path.xlsx` contains the same demonstration samples for viewing in Excel. Open `path.csv` in the replay launch.

## Replay

Stop the navigation launch and run:

```bash
ros2 launch turtlesim_replay replay.launch.py csv:="$PWD/path.csv"
```

The player drops the first five seconds of recorded data. It positions the turtle at the first retained pose with the pen lifted, then waits five seconds before drawing. It follows the retained waypoints in order using pose feedback and turns to the final recorded heading. It centers the trajectory and scales it uniformly if needed to fit the canvas. It also accepts older recordings whose time column is named `time_s`. `skip_seconds` and `delay` can be set separately on the launch.

## Map the academy

The default YAML/PGM map comes from a horizontal slice of the world mesh at LiDAR height. Regenerate it after geometry changes with `/usr/bin/python3 tools/build_academy_map.py` (requires `python3-pil`). To build a map from LiDAR instead, start mapping mode:

```bash
ros2 launch academy_robot_bringup mapping.launch.py
```

In sourced terminals, drive through the academy and then save the map:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f "$PWD/academy_slam" --ros-args -p use_sim_time:=true
```

Use `map:="$PWD/academy_slam.yaml"` on the navigation launch. In RViz, use **2D Pose Estimate** to align the robot with the saved map before sending a goal.

To try the included LiDAR map or replay the route recorded on it:

```bash
ros2 launch academy_robot_bringup navigation.launch.py map:="$PWD/academy_slam_try1.yaml" csv:="$PWD/slam_navigation_run.csv"
# Stop the navigation launch before replaying.
ros2 launch turtlesim_replay replay.launch.py csv:="$PWD/my_maps_slam_try1_test.csv"
```

## ROS interfaces

| Interface | Message or service | Used by |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Nav2 final output, Gazebo drive, dashboard |
| `/scan` | `sensor_msgs/msg/LaserScan` | SLAM, AMCL, costmaps and collision monitor |
| `/odom` | `nav_msgs/msg/Odometry` | Nav2, recorder and dashboard |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Nav2, RViz and dashboard |
| `/plan` | `nav_msgs/msg/Path` | Dashboard plan and goal fallback |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Dashboard goal when published |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Dashboard and Nav2 pose transforms |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Dashboard goal, feedback, result and cancellation |
| `/navigate_to_pose/_action/status` | `action_msgs/msg/GoalStatusArray` | Dashboard navigation state |
| `/path_recorder/set_recording` | `std_srvs/srv/SetBool` | Dashboard recording control |
| `/path_recorder/recording_status` | `std_srvs/srv/Trigger` | Dashboard recording indicator |
| `/turtle1/cmd_vel` | `geometry_msgs/msg/Twist` | Replay motion command |
| `/turtle1/pose` | `turtlesim/msg/Pose` | Replay feedback |

Dashboard input names are parameters (`cmd_topic`, `odom_topic`, `map_topic`, `plan_topic`, `goal_topic`, `status_topic`). Set `stamped_commands:=true` on stacks publishing `TwistStamped`. Map pose comes from TF, using configurable `map_frame` and `base_frame`.

## Sources and development

The robot geometry and academy mesh came from Youssef Sameh’s earlier Obstacle Avoidance project. The course's simulation example informed the direct Gazebo differential drive, bridge and launch structure. The mapping parameters came from the course navigation workspace. The maximum range matches the simulated LiDAR, and the scan-correlation deviation fits the 0.005 m search grid. The Nav2 configuration and RViz view started from the local Jazzy examples and were configured for this robot.

The course archive `Final_Projec_Needed_Files.zip` supplied the recorder and replay starters. The recorder uses the starter’s odometry callback, periodic sampling, quaternion conversion and CSV layout, with recording services for the dashboard. The replay completes the starter’s velocity publisher, pose subscriber and timer, and uses its pose-feedback waypoint approach with the project’s startup delay, canvas scaling and final heading.

Codex assisted with the Qt dashboard. The SLAM mapping, navigation and replay demos were recorded by Youssef Sameh.

## Verification

- Built all five packages on ROS 2 Jazzy and expanded and parsed the robot URDF.
- Ran Gazebo and Nav2 in server mode. The robot reached the test goal near `(2.80, -0.20)` in the map frame, and Nav2 accepted cancellation of a second goal. The Qt dashboard received live odometry, localization, map and plan data, controlled recording, paused and cleared plots, and exported CSV and PNG.
- Replayed a test recording in Turtlesim. The player kept samples at or after 5 seconds, applied the startup delay, and stopped within 0.04 turtle units and 0.04 radians of the final recorded pose. The Excel copy was checked against the packaged CSV.
- Launched SLAM Toolbox with the simulated scan and saved its 346 × 154 occupancy grid at 0.05 m per cell to a temporary YAML/PGM pair.
