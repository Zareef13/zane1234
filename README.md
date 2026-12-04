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
ros2 param set /mission_manager detector_threshold 0.6     # pushed to the detector
ros2 param set /mission_manager person_clear_time 4.0
ros2 param set /mission_manager rudolph_confirm_window 2.5  # if the detector runs slowly
ros2 param set /frontier_exploration progress_timeout 30.0
ros2 topic echo /mission_state                             # exploring / stop_sign / pedestrian / celebrating / done
```

Float parameters need a decimal point (`4.0`, not `4`).

### Live web dashboard (extra credit)

`dashboard.py` serves a page with the robot's camera view (the detector's
boxes included), the current mission state with a stop-sign countdown, stops
obeyed, pedestrian waits, distance driven, the path with each find marked, and
a log of events. A voice button makes the browser read each event aloud. The
node only listens and publishes nothing, so the mission runs the same with or
without it. It needs only Python and ROS, nothing to install.

```bash
# Add dashboard:=true to the usual autonomy launch, then open http://localhost:8080
ros2 launch autonomy_repo frontier_exploration.launch.py use_sim_time:=false rviz:=false dashboard:=true
```

Click the Voice button once; browsers block sound until someone clicks the page.
Add `dashboard_host:=0.0.0.0` to let other computers on the network open it,
and `dashboard_port:=8081` if 8080 is taken. The camera comes from
`/detector_image/compressed`, published by the robot's camera launch, and the
node only pulls it over Wi-Fi while a page is open.

Preview without ROS on any computer with Python 3:
`python3 autonomy_repo/scripts/dashboard_server.py --demo`, then open
http://localhost:8080. In Gazebo, which has no camera, add `dashboard:=true` to
`demo_sim.launch.py` and run `python3 src/zane1234/autonomy_repo/test/fake_camera.py`
in another sourced terminal for sample camera frames.

### Tests

```bash
python3 -m pytest src/zane1234/autonomy_repo/test -q # from ~/autonomy_ws
```
