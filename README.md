# We Build Autonomous Robots

## Final demo: Saving Christmas

Explore the course, stop at stop signs (≥5 s), wait for pedestrians to leave,
and celebrate when Rudolph (detected as a **teddy bear**) is found.

See the [Ubuntu demo guide](UBUNTU_DEMO.md) for setup and a two-terminal rehearsal.

### Nodes (`autonomy_repo/scripts`)

| File | Job |
|---|---|
| `frontier_exploration.py` | Compares reachable viewpoints by predicted lidar gain, driving distance, and wall clearance. It sends position goals to `/cmd_nav` and retries stalled routes. |
| `navigator.py` | A* routes through mapped free space. The controller follows reachable waypoints using the measured pose, slows down at turns, and replans when a route is blocked. It holds at traffic stops and turns in place for the configured Rudolph dance. |
| `mission_manager.py` | Reads `/detector_class` and `/exploration_complete`, manages traffic holds, celebrates and marks finds in RViz. It sets the detector's classes and threshold. |
| `mission_rules.py` | The decision rules as plain Python, no ROS. Tested in `autonomy_repo/test`. |
| `sim_detector.py` | Emits the robot detector's Boolean and class messages. It places/removes pedestrian and Rudolph props in Gazebo and detects Rudolph when the robot approaches the prop. |

### Run it on the robot

Stop Gazebo and use fresh terminals with the assigned `ROS_DOMAIN_ID` and
`ROS_LOCALHOST_ONLY=0` on the robot and lab computer. Build and source the
updated `asl-tb3-driver` checkout on the robot. Its launch selects
`geometry_msgs/msg/Twist` for the motor driver. Its detector provides
`target_classes` and `/detector_class`, which the mission needs to distinguish
the three objects. Use `ros2 pkg prefix asl_tb3_driver` to confirm which install
the robot is using.

From the robot's workspace, after sourcing its ROS environment, run
`colcon build --packages-select asl_tb3_driver --symlink-install` and
`source install/local_setup.bash`.

```bash
# Robot SSH, terminal 1: base, lidar, SLAM, camera, and detector
ls -l /dev/ttyACM*
echo "$TURTLEBOT3_MODEL"
ros2 launch asl_tb3_driver bringup.launch.py camera:=true

# Lab computer, terminal 2: inspect the base before launching autonomy
ros2 topic info /cmd_vel -v
ros2 topic echo /odom --once
ros2 node info /mobilenet_detector
```

Before starting motion, check that the base subscribes to `/cmd_vel` with type
`geometry_msgs/msg/Twist` and publishes fresh odometry. The last attempt had
zero subscribers and no `/odom`. If that repeats, check the base power, USB
connection, serial device and `turtlebot3_node` startup log on Goldie. For a
different serial device, add `usb_port:=/dev/ttyACM1` with the actual path.

To check all three props while stationary, set the detector classes and check
its output before starting autonomy. The mission manager applies these
settings again when it starts.

```bash
ros2 param set /mobilenet_detector target_classes "['stop sign', 'person', 'teddy bear']"
ros2 param set /mobilenet_detector threshold 0.5
ros2 topic echo /detector_class
```

```bash
# Lab computer, terminal 3: starts autonomous motion when map and pose arrive
ros2 launch autonomy_repo frontier_exploration.launch.py use_sim_time:=false rviz:=false
```

During the run, expect `Detector set to ...`, `Sent frontier goal: ...`, and
`RUDOLPH FOUND`. Use `rviz:=true` on a lab computer with a working display.

### Run it in simulation

```bash
# Build from the workspace root.
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy_repo asl_tb3_sim --symlink-install

# In each simulation terminal, source both environments and isolate ROS to the VM.
source /opt/ros/humble/setup.bash
source ~/autonomy_ws/install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 IGN_PARTITION=saving_christmas_sim
export GZ_PARTITION="$IGN_PARTITION"

# Terminal 1 (project_city by default, or add course:=maze)
DISABLE_GUI=1 INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py

# Terminal 2, after sourcing both environments and setting the same ROS domain
cd ~/autonomy_ws
python3 src/zane1234/autonomy_repo/test/rehearse_demo.py
```

The rehearsal keeps the stop-sign detection active through the 5.5 s hold and
until the robot drives more than 1 m past the stopping point. It then places a
pedestrian in Gazebo, holds the robot while the pedestrian is present, removes
the pedestrian and waits for the robot to reach another frontier before it
places Rudolph. The check uses velocity commands, Gazebo odometry, and RViz
marker messages. It checks that the robot turns both ways in place, resumes
exploration, and stops after the explorer reports completion. Run one Gazebo
instance at a time and stop it before restarting the rehearsal.

To watch exploration on its own, leave the scene empty and watch for
`Reached the goal` in the launch terminal.

### Automatic traffic course

Use the same environment setup above, then launch the city in one terminal.
This mode sets up the signs, pedestrian crossings, and Rudolph automatically.

```bash
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py rviz:=true traffic_course:=true
```

The city has four stop signs, including its original sign. Pedestrians appear
at crossing points as the robot approaches and leave after seven simulated
seconds. Rudolph is in the southwest corner at `[0.45, 0.35]`, about 3 m from
the spawn in a straight line. Detections in this mode use proximity and wall
occlusion. If lidar has already mapped the course and Rudolph is still missing,
the robot checks reachable viewpoints it has yet to visit. Watch the green
planned route in RViz. The added decorative signposts are visible in Gazebo
and filtered from lidar so they do not narrow the driving lanes.

The explorer samples viewpoints from different frontier groups. It predicts
new lidar returns by casting rays from each viewpoint, then discounts that
gain by driving distance through known free space. Each mapping goal logs
the route length and the predicted number of unseen cells. In RViz, the gold
dot marks the selected viewpoint and blue shading marks unknown regions that
appear enclosed at the robot's scale. The overlay checks for clearance through
gaps in the mapped walls and whether the region connects to the robot's reachable
area or the edge of the map. The occupancy map retains those cells as unknown.
Completion reports enclosed and other unknown cells.

The navigator uses a circular buffer around the robot and gives routes more
room from walls when the map allows it. The preference adds to the cost of a
route, so a narrow lane stays usable if it clears the buffer. A* shortcuts
respect both the buffer and the route cost. The robot steers while moving where
it can and ends frontier goals at its arrival heading. The simulator checks
the commanded arc against the latest lidar scan and tries another frontier if
a route stays blocked.

### Manual traffic rehearsal

For a visual city rehearsal with the permanent stop sign detected by distance,
start Gazebo and RViz in Terminal 1. The sign stays in the world after the hold.

```bash
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py rviz:=true auto_stop_sign:=true
```

After the sign hold, use Terminal 2 to place Rudolph near the southwest corner
of the city, about 3 m from the starting position in a straight line, and show
the pedestrian. Keep the pedestrian present for as long as you want the robot
to wait. The final command removes the pedestrian and keeps Rudolph in the world.

```bash
ros2 param set /mobilenet_detector rudolph_position '[0.45, 0.35]'
ros2 param set /mobilenet_detector visible_classes "['person', 'teddy bear']"
ros2 param set /mobilenet_detector visible_classes "['teddy bear']"
```

The robot continues exploration after 3 s without a pedestrian detection.
Rudolph is reported within 0.55 m of the prop. These detections use Gazebo
positions and scene controls. Check the real camera with the real props.

In the simulator, the Rudolph dance is a four-second turn right and left in
place. Pedestrian and stop-sign holds take priority. The robot continues to
reachable frontiers after the dance. The 360-degree simulated lidar lets the
map settle at the final frontier without a separate spin. The mission ends
when it has both found Rudolph and exhausted the reachable frontiers. Watch
`/mission_state` for the dance and completion and `/exploration_complete`
for coverage.

The simulator accepts `explore_after_rudolph:=false` to finish after the dance
and `celebration_duration:=0.0` to disable the dance. The hardware launch
defaults to stopping on Rudolph. Its launch arguments can enable the same
dance and exploration behavior.

### Tuning in the arena

All thresholds are ROS parameters, so they can be changed while running:

```bash
ros2 param set /mission_manager confirm_count 1           # stop on first accepted sign report (default)
ros2 param set /mission_manager detector_threshold 0.6     # pushed to the detector
ros2 param set /mission_manager person_clear_time 4.0
ros2 param set /mission_manager rudolph_confirm_window 2.5  # if the detector runs slowly
ros2 param set /frontier_exploration progress_timeout 30.0
ros2 topic echo /mission_state                             # exploring / stop_sign / pedestrian / celebrating / done
```

Float parameters need a decimal point (`4.0`, not `4`).

### Live web dashboard

The dashboard is read-only: it subscribes to ROS data and never publishes driving commands. It shows mission status, event history and timings, distance, raw camera, road highlights, paint mask, optional object-detector camera, the live SLAM occupancy map, planned/smoothed routes, exploration overlays, goal, lidar, commanded/odometry motion, and road observations. Calibration, IMU, transforms, optional battery data, source timestamps and freshness are available in the expanded data panel and JSON download.

For the photo arena with real rendered camera images:

```bash
ros2 launch autonomy_repo demo_sim.launch.py course:=demo_arena \
  road_vision:=true traffic_course:=true dashboard:=true rviz:=true
```

Open **http://localhost:8080** and use **Camera view** to switch between Raw camera, Road highlights, Paint mask and Object detector. The object-detector image and battery are normally unavailable in this simulation; they are displayed only when their real topics exist. No fake camera publisher is needed.

For hardware, add `dashboard:=true` to `frontier_exploration.launch.py use_sim_time:=false`. The existing camera bringup supplies `/image` and `/detector_image/compressed`. Add `road_vision:=true` to start the road-marking detector with the mission. Map-projected paint also needs the real camera calibration and optical-frame TF; camera highlights alone do not establish correct projection. Topic parameters on `dashboard.py` are `raw_image_topic`, `road_image_topic`, `mask_image_topic`, and `image_topic` (object detector). Set `best_effort_camera:=true` if the raw image publisher uses best-effort QoS.

Add `dashboard_host:=0.0.0.0` to either launch to view it from another computer at `http://<Ubuntu-IP>:8080`; use `dashboard_port:=8081` if the port is occupied. Streams subscribe only when viewed and stop after the viewer leaves. The webpage works without an external font service. Voice remains optional and requires a click.

Mission timers use ROS time, so Gazebo holds are measured in simulated seconds. Freshness and camera FPS use wall time. The map is the live SLAM result; the known arena model is not substituted for it. The canvas respects the map origin, resolution and orientation. The lidar panel stays in its sensor frame. Routes are the last published plans, and absent data is shown as waiting/unavailable.

The interactive map adds a camera-derived road layer: timestamped ground projection, known-free-space/occlusion checks, repeated-observation cells, and point inspection. The camera and map sit side by side below mission control and the event log. The map automatically fits the arena, with layer toggles and PNG export. The layer starts collecting when the dashboard starts; run it from the beginning of the demo to cover the explored route. This is a flat-ground visualization estimate, not lane-following control. [Projection requirements and limits](UBUNTU_DEMO.md#road-marking-map-layer).

HTTP endpoints: `/status` (mission, telemetry and metadata), `/map.png?v=<version>` (occupancy image), and `/stream?camera=raw|road|mask|detector` or `/frame?camera=...` for camera images. The display downsamples long routes, lidar scans and large exploration overlays; it is a monitor, not a lossless ROS recorder.

Preview without ROS using `python3 autonomy_repo/scripts/dashboard_server.py --demo`. This is explicitly labeled scripted replay with illustrative frames. For the live simulator and verification commands see [UBUNTU_DEMO.md](UBUNTU_DEMO.md#live-website-with-camera-and-navigation-data).

### Tests

```bash
python3 -m pytest src/zane1234/autonomy_repo/test -q # from ~/autonomy_ws
```

For exact detection thresholds, the simulator/hardware distance distinction, and real-model image and ROS replay checks without the robot, see [Hardware vision checks](HARDWARE_VISION_CHECK.md).

For live Gazebo camera tests using the actual MobileNet driver, including distance, slant, partial views and mission reactions, see [MobileNet simulation tests](MOBILENET_SIM.md).

For the course setup using the supplied onboard MobileNet, follow the [complete hardware extraction procedure](HARDWARE_EXTRACTION.md): stationary prop checks, hardware launch, and a 40-minute rehearsal. An optional alternative laptop-detector setup is documented in [Hardware handoff](HARDWARE_HANDOFF.md).

The arena uses a [3D Rudolph plush model](RUDOLPH_MODEL.md) based on the supplied toy photos; a one-terminal preview is included.

Navigation validation: [NAVIGATION_STRESS.md](NAVIGATION_STRESS.md). Simulation clock, camera rate, and bounded recovery: [SIM_TIMING_AND_RECOVERY.md](SIM_TIMING_AND_RECOVERY.md).
