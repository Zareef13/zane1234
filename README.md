# We Build Autonomous Robots

## Final demo: Saving Christmas

Explore the course, stop at stop signs (≥5 s), wait for pedestrians to leave,
and celebrate when Rudolph (detected as a **teddy bear**) is found.

### Nodes (`autonomy_repo/scripts`)

| File | Job |
|---|---|
| `frontier_exploration.py` | Picks the nearest frontier and sends it to `/cmd_nav`. Watchdog drops goals with no progress (20 s) or that take too long (90 s); retries blacklisted goals once; turns 360° before declaring the map explored. |
| `navigator.py` | A* + spline tracking. Holds still on `/pause_navigation`, resumes the saved goal, and wiggles for 6 s on `/mission_complete`. |
| `mission_manager.py` | Reads `/detector_class`, decides stop / wait / celebrate, publishes `/pause_navigation` and `/mission_complete`, marks each find in RViz (`/mission_markers`). Sets the detector's classes and threshold itself. |
| `mission_rules.py` | The decision rules as plain Python, no ROS. Tested in `autonomy_repo/test`. |

### Run it on the robot

Use the same `ROS_DOMAIN_ID` in every terminal.

```bash
# Robot (ssh aa274@goldie), terminal 1: base, lidar, SLAM
ros2 launch asl_tb3_driver bringup.launch.py camera:=false
# Robot, terminal 2: camera + detector
ros2 launch asl_tb3_driver test_detector.launch.py

# Laptop, terminal 3: everything else (opens RViz)
ros2 launch autonomy_repo frontier_exploration.launch.py use_sim_time:=false
# Laptop, terminal 4 (optional): what the detector sees
ros2 run rqt_image_view rqt_image_view /detector_image/compressed
```

Expect in terminal 3: `Detector set to ['stop sign', 'person', 'teddy bear'] at threshold 0.50`,
then `Sent frontier goal: ...`. Stop the robot with Ctrl+C in terminal 3.

### Run it in simulation

```bash
ros2 launch asl_tb3_sim maze.launch.py
ros2 launch autonomy_repo frontier_exploration.launch.py
```

The simulator has no camera detector. Fake one from another terminal
(a few messages in a row; a single message is ignored on purpose):

```bash
ros2 topic pub -r 10 -t 8 /detector_class std_msgs/msg/String "data: 'stop sign'"
ros2 topic pub -r 10 -t 40 /detector_class std_msgs/msg/String "data: 'person'"   # 4 s pedestrian
ros2 topic pub -r 10 -t 10 /detector_class std_msgs/msg/String "data: 'teddy bear'"
```

### Tuning in the arena

All thresholds are ROS parameters, so they can be changed while running:

```bash
ros2 param set /mission_manager detector_threshold 0.6     # pushed to the detector
ros2 param set /mission_manager person_clear_time 4.0
ros2 param set /frontier_exploration window_size 9         # narrow lanes
ros2 param set /frontier_exploration progress_timeout 30.0
ros2 topic echo /mission_state                             # exploring / stop_sign / pedestrian / done
```

Float parameters need a decimal point (`4.0`, not `4`).

### Tests

```bash
python3 -m pytest autonomy_repo/test -q
```
