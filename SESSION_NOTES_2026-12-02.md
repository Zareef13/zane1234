# Session notes: 2 Dec 2026 (Saving Christmas final demo)

**Status:** the demo code is written and tested on the laptop, but it has not run on the robot yet. The first full robot run failed because goldie's **motor driver was not running**: the robot never received any velocity commands. Fix that first (see *Next steps*).

How to run everything is in [README.md](README.md).

---

## What changed

**Removed:** `final_project/`. It duplicated `autonomy_repo` and the team decided not to use it.

**New:**
- `autonomy_repo/scripts/mission_manager.py` reads `/detector_class` and decides what the robot does:
  - stop sign: stop for 5.5 s, then ignore stop signs until the robot has moved 1 m
  - person: stop until no person has been seen for 3 s
  - teddy bear (Rudolph): stop for good, print a banner, publish `/mission_complete`

  It also sets the detector to `['stop sign', 'person', 'teddy bear']` at threshold 0.5 on startup, so nobody has to edit the robot's launch files, and it puts a marker in RViz where each object was seen (extra credit).
- `autonomy_repo/scripts/mission_rules.py`: the same rules as plain Python, with no ROS.
- `autonomy_repo/test/test_mission_rules.py`: 10 tests for those rules (`python3 -m pytest autonomy_repo/test -q`).

**Changed:**
- `frontier_exploration.py`: same frontier method. The stop-sign code moved to the mission manager. Added:
  - pausing on `/pause_navigation`, and stopping on `/mission_complete`
  - a goal watchdog: drop a goal after 20 s without progress, or after 90 s in total (the clock stops while paused)
  - one retry of blacklisted goals when nothing else is left
  - a 360° look-around before reporting "Exploration complete"
  - every threshold as a ROS parameter
- `navigator.py`: wiggles for 6 s when the mission is complete, and ignores goals afterwards. Also fixes a crash: a goal at the robot's own position made the course's `BaseNavigator` crash on the next map update.
- `frontier_exploration.launch.py`: starts the mission manager, and adds `rviz:=`, `state_publisher:=` and `mission:=` switches.
- `rviz/default.rviz`: shows the `/mission_markers` finds.

## Tested so far (laptop only, isolated ROS domain)

| Test | Result |
|---|---|
| Rule tests (10) | Pass |
| Mission manager with a fake detector | Pass. Stopped 5.5 s for the sign, ignored the same sign again, resumed 3.3 s after the pedestrian left, finished on Rudolph, configured the detector, published 3 markers |
| Explorer and navigator on a synthetic map | Pass. Watchdog dropped the stuck goal; no goals and zero velocity while paused; watchdog clock stopped during the pause; 6 s celebration then still |
| Look-around on a fully explored map | Pass after the navigator crash fix. 3 turns of 120°, then "Exploration complete" |
| Gazebo maze simulator | **Not run yet** |
| Real robot / track | **Failed**: see below |

## What went wrong

1. **The robot didn't move (open).** The navigator published turn commands, but `/cmd_vel` had **0 subscribers**. The laptop could see SLAM, the lidar, the camera and the detector from goldie, but not `turtlebot3_node` (the motor driver), and there was no `/odom`. SLAM kept logging `Message Filter dropping message ... queue is full`, because it has no odometry without the driver. The explorer correctly dropped the goal after 20 s. Likely causes: the motor board (OpenCR) is switched off or unplugged, or the battery is low.
2. **The stop sign wasn't detected at first.** `camera.launch.py` starts the detector with `["person", "airplane"]` at threshold 0.9. With `test_detector.launch.py` (threshold 0.5), detection worked. The mission manager now sets the classes and threshold automatically.
3. **Setup trouble along the way:**
   - `ros2 asl_tb3_sim ...` was missing `launch`
   - `param get` was used where `param set` was needed
   - the detector node is called `/mobilenet_detector`, not `/detector`
   - terminals had different `ROS_DOMAIN_ID`s
   - one launch file on goldie refers to a misspelled package, `asl_tb3_drivers`
4. **A test mistake by Claude:** two laptop test runs (about 25 s each, around 4:30 pm) accidentally published fake `/state` and `/detector_class` messages on **domain 1**, not the isolated test domain. Nothing was running on domain 1 when checked afterwards.

## Next steps (in order)

1. **Fix the motor driver on goldie.**
   - Turn on the base's power switch, check the battery, and check the USB cable from the OpenCR board.
   - On goldie, `ls /dev/ttyACM*` must show `/dev/ttyACM0`.
   - Restart bringup. On the laptop, `ros2 topic info /cmd_vel` must show **Subscription count: 1** and `/odom` must exist.
   - If it still fails, find the driver error in the newest `~/.ros/log/<folder>/launch.log`.
2. **Check the detector with the robot standing still.** Each object at about 1 m should change `ros2 topic echo /mission_state` to `stop_sign`, `pedestrian` or `done`. Also run `ros2 topic hz /detector_class`: if it's **below about 4 Hz**, lower `confirm_count` and `rudolph_confirm_count` (commands are in the README).
3. **Run the Gazebo maze simulator** with fake detections (README, "Run it in simulation").
4. **Arena, exploration only** (`mission:=false`). If it reports "Exploration complete" too early, try `window_size 9`.
5. **Arena, full run.** Check that it stops for at least 5 s at each sign, waits for the pedestrian and celebrates at Rudolph. Repeat 3 times and write down any parameter changes so they can become the defaults.
6. **Open questions:**
   - Default detector model or the section 6 fine-tuned one? Keep whichever detects all three objects.
   - Stop when the sign is first seen (current behaviour) or only when close? Stopping close needs box sizes from the course detector.
7. **Each teammate** prepares to explain one module: explorer, mission manager, or navigator plus launch file.
