# Hardware extraction: complete step-by-step demo procedure

This follows `src/context/section6.png` (Tasks 3.1–3.6) and `section7.png` (Tasks 3.1–4.3): camera and pretrained MobileNet on the robot; exploration, navigation and mission decisions on the laptop. No retraining or laptop detector is required by this procedure. These are checkout instructions, not a record of a successful hardware run.

Use three terminal tabs throughout: **Terminal 1** is the robot SSH session; **Terminal 2** runs laptop checks and then mission software; **Terminal 3** runs monitoring or the stationary dashboard. Stop continuous echo/rate tools with Ctrl+C before the next command.

Ask the CA for the assigned robot name, ROS domain, SSH password, robot model, and physical stopping procedure. The guard's chassis geometry is based on the simulated Burger; verify the assigned robot has the expected dimensions. Do not assume a larger model has the same clearance.

## Prepare the laptop now

Use the local updated checkout; new local files are not automatically present on a teammate's computer or GitHub. From the workspace:

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy_repo --symlink-install
source install/local_setup.bash
python3 -m pytest src/zane1234/autonomy_repo/test/test_mission_rules.py -q
```

Stop the simulation and its autonomy launch before connecting to the hardware domain. In each laptop terminal, source ROS and this workspace, then set the assigned domain:

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
read -rp 'Assigned ROS_DOMAIN_ID: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
```

Do not run `run_full_sim.sh` on hardware: it selects an isolated simulation domain and launches simulated sensors. Stop any old dashboard on the port you intend to use; open the new run's port, not an old dashboard tab.

## First 10 minutes: robot bringup and interfaces

Terminal 1: SSH as in the handout, substituting the actual robot name:

```bash
read -rp 'Assigned robot name: ' ROBOT_NAME
ssh "aa274@${ROBOT_NAME}.local"
```

Inside that SSH shell:

```bash
micromamba activate ros_env
read -rp 'Assigned ROS_DOMAIN_ID: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
echo "$TURTLEBOT3_MODEL"
ros2 launch asl_tb3_driver bringup.launch.py camera:=true
```

Keep this running. Do not also launch `test_detector.launch.py`: that would start another camera/detector alongside camera-enabled bringup.

Terminal 2, laptop: inspect each interface. Timeout exits mean no sample arrived in that period and require investigation, not that the interface passed.

```bash
ros2 node info /mobilenet_detector
ros2 topic info /detector_class -v
ros2 topic info /cmd_vel -v
timeout 10 ros2 topic echo /odom --once --field header
timeout 10 ros2 topic echo /scan --once --field header --qos-reliability best_effort
timeout 10 ros2 topic echo /map --once --field info --qos-durability transient_local
timeout 10 ros2 run tf2_ros tf2_echo map base_footprint
```

Pass conditions:

- `/detector_class` has one real detector publisher and type `std_msgs/msg/String`. The handouts only guarantee `/detector_bool`; a Boolean cannot tell the mission which of three classes was seen. If class output is missing, the assigned robot needs a compatible class-output extension. Our local driver and bundled patch implement it, but do not blindly apply the entire patch to a different course-driver revision. Check the installed source with the CA before integration.
- The motor driver subscribes to `/cmd_vel` as `geometry_msgs/msg/Twist`; other passive subscribers do not prove the base receives commands. The previous robot attempt had no motor subscriber and no odometry.
- Odometry, scan, map and map-to-base TF arrive and continue updating. Check their frame names and timestamps. The guard uses scan-to-`base_footprint` TF; missing/stale scans can prevent motion.

## Next 10 minutes: real props, stationary

Before starting navigation:

```bash
ros2 param set /mobilenet_detector target_classes "['stop sign', 'person', 'teddy bear']"
ros2 param set /mobilenet_detector threshold 0.5
ros2 param get /mobilenet_detector target_classes
ros2 param get /mobilenet_detector threshold
ros2 topic echo /detector_class
```

Show each actual prop separately, with empty-background intervals. Check approaching, close, slanted and partly cropped views. Expected labels are `stop sign`, `person` for Captain America, and `teddy bear` for the Rudolph proxy. Inspect the annotated `/detector_image/compressed` feed in the dashboard or the Section 6 RViz decompression setup. A visible box alone does not establish the expected class was accepted.

Stop the class echo with Ctrl+C. In **Terminal 2**, start only the mission manager. Navigation/exploration and teleoperation must still be stopped:

```bash
ros2 run autonomy_repo mission_manager.py --ros-args \
  -p use_sim_time:=false -p explore_after_rudolph:=false \
  -p celebration_duration:=0.0
```

The mission manager itself does not publish motor commands. In **Terminal 3**, after sourcing the workspace and setting the same assigned domain, start the dashboard:

```bash
ros2 run autonomy_repo dashboard.py --ros-args \
  -p use_sim_time:=false -p port:=8081 -p best_effort_camera:=true
```

Open **http://localhost:8081** and select **Object detector** in the camera selector. Observe labels and the event log together. A missing robot pose during this standalone test is expected because the laptop state publisher has not started. An existing process on port 8081 must be stopped first so you do not inspect a stale run.

Keep other props out of view while presenting each one. Test clear frontal views, angled views, approach distance and close/cropped views. Acceptance sequence:

| Test | Action | Required result |
|---|---|---|
| Empty scene | Watch the arena without any target | No false stop, pedestrian or Rudolph events |
| Stop sign | Present the sign and keep it visible | `stop_sign`, hold about 5.5 seconds, then `exploring` even while the same sign remains visible |
| Pedestrian | Present Captain America continuously for 10–15 seconds | Remains `pedestrian`; does not resume while the toy is present |
| Pedestrian removal | Remove the toy | Resumes after about three seconds without person reports |
| Rudolph, last | Present the plush | Two accepted `teddy bear` reports within five seconds produce `done` |
| After Rudolph | Continue observing despite changing labels | Remains `done` |

A single recognition frame is not a pass. If the robot would resume while Captain America remains present, detection continuity failed. If Rudolph repeatedly becomes `person` before confirmation, recognition remains unresolved. Empty scenes and the other props must not cause false Rudolph completion.

Restart the standalone mission manager for repeated Rudolph trials: completion is deliberately latched. In Terminal 3 you can stop the standalone dashboard and inspect either of these streams directly:

```bash
ros2 topic echo /detector_class
```

```bash
ros2 topic hz /detector_image/compressed
```

The second measures delivered annotated-frame rate, not a pure inference benchmark. `/detector_class` rate counts only positive reports, not all processed frames. Use Ctrl+C to stop each monitor. Never publish fake detections on the hardware domain to make this test pass.

Stop the stationary mission manager in Terminal 2 and dashboard/monitor in Terminal 3 before the full launch. Leave robot bringup in Terminal 1 running. The stationary check verifies detection-driven state changes, not physical braking distance.

## Next 10 minutes: full software and controlled movement

With Terminal 1 still running, stop the stationary mission manager and echo. Terminal 2 on the laptop:

```bash
ros2 launch autonomy_repo frontier_exploration.launch.py \
  use_sim_time:=false rviz:=true \
  lidar_guard:=true explore_after_rudolph:=false \
  celebration_duration:=4.0 \
  road_vision:=true \
  dashboard:=true dashboard_port:=8081 \
  dashboard_best_effort_camera:=true
```

This starts autonomous motion as soon as map/pose are available. Open **http://localhost:8081**. Confirm the website shows a fresh map, robot pose, raw camera and detector camera; select Road highlights to check road vision. Confirm `/mission_manager` uses `use_sim_time=false`, `rudolph_confirm_count=2` and `rudolph_confirm_window=5.0` with `ros2 param get` in the third terminal. The navigator also needs `use_sim_time=false`.

In Terminal 3, verify the actual running parameters:

```bash
ros2 param get /mission_manager use_sim_time
ros2 param get /Navigator use_sim_time
ros2 param get /mission_manager rudolph_confirm_count
ros2 param get /mission_manager rudolph_confirm_window
ros2 param get /mission_manager explore_after_rudolph
ros2 param get /Navigator lidar_guard
ros2 param get /Navigator clearance_window
ros2 param get /Navigator lidar_clearance
```

Expected in order: **false, false, 2, 5.0, false, true, 7, 0.17**. These values describe the current local code, not unmodified software on another machine. The mission log should also confirm detector classes and threshold.

Physically observe short approaches: stop before entering the crossing; stay stopped while the toy remains; resume when it is removed; maintain body clearance around bends. The classifier has no object-distance output, and the simulated geometry thresholds do not apply to it. Seeing a stop or person label too late is a failed approach even if the state transition is correct. A scan-based guard is not evidence that camera-based pedestrian stopping works.

Keep the robot's physical stop/power control accessible with the CA. Stop the autonomy launch with Ctrl+C at the end of a trial and confirm motion stops. Start a fresh full launch before the final run so mission completion and dashboard trail state reset.

## Which features require additional hardware input?

| Feature | What must be checked |
|---|---|
| SLAM, exploration, routes, live map | Fresh lidar/odom/TF/map; actual body clearance and navigation through the real passages |
| Sign and pedestrian behavior | Accepted real-camera labels early enough; sustained toy detection, not just a single success |
| Rudolph and celebration | Two correct proxy reports in five seconds; no false finds; bounded dance and permanent completion. Traffic interrupts the terminal dance and leaves the robot stopped |
| Road highlights in camera image | `/image` reaches the road detector; actual lighting produces correct masks |
| Road paint positioned on the map | Matching real `/camera_info` calibration and camera optical-frame TF at image timestamps, plus map/odom TF |
| Lane following | Not implemented: road overlays do not constrain the navigator to painted lanes |

The local course `camera.launch.py` starts `cam2image` and image transport, but does not explicitly provide calibration or the camera mounting transform. Check calibration and image frame on the assigned robot:

```bash
ros2 topic info /camera_info -v
timeout 10 ros2 topic echo /camera_info --once --qos-reliability best_effort
timeout 10 ros2 topic echo /image --once --field header --qos-reliability best_effort
```

The real calibration must match the image resolution and optical frame. That frame needs a valid mounting transform connected through the robot to odometry. The dashboard checks transforms at the image timestamp. Without them, highlights can work while map paint reports “Waiting for camera calibration” or a transform error. Use measured calibration/mounting geometry, not the simulated camera pose. Prioritize the core mission if this calibration is unavailable.

## Last 10 minutes: complete rehearsal

Run the full sequence using the actual props and observe the camera labels and event log together. Record what failed: missed label, wrong label, late stop, missing TF, blocked navigation, or stale website. Passing our software tests does not establish hardware recognition or collision-free operation; the physical rehearsal is the final check. If Rudolph still changes between person/bird/teddy bear before confirmation, the model's recognition remains unresolved.

After physically repositioning the robot, restart/reinitialize mapping through the course procedure if the existing SLAM pose is invalid. Restart the complete laptop launch for a fresh mission latch and dashboard trail. Observe actual stopping locations and body clearance, not only the event log or the robot-center arrow.

## Why the simulated camera could get so close to the fence

The former demo-arena launch reduced the occupancy inflation window to five cells when the lidar guard was enabled. At 5 cm map resolution this used a 10 cm inflation radius, compared with the approximately 12.5 cm radius enclosing the simulated chassis during rotation. Map cells and tracking error add uncertainty. The guard intentionally permits motion parallel to an already-close obstacle to avoid trapping the robot. The visual fence posts are 4.3 cm thick, while the underlying collision walls are 2.2 cm thick, so the visible surface protrudes about 1.05 cm beyond the collision surface on each side.

The default simulation window is now seven cells (15 cm inflation radius at 5 cm resolution), shared by frontier selection and navigation. The navigator's scan buffer is now 17 cm from the base origin, not 17 cm from the robot's body. In-place turns preserve 1.5 cm body clearance where available; if already closer, they must preserve or improve the initial clearance. The existing allowance for parallel/escaping motion remains. An idealized 40 cm corridor remains traversable in both planner and scan-guard regression tests.

The expanded suite passes 240 tests, including close-wall stopping arcs and bounded retreat cancellation. Moving Gazebo stress tests and their limits are recorded in [NAVIGATION_STRESS.md](NAVIGATION_STRESS.md). Hardware validation remains necessary. The screenshot cannot establish the exact physical gap. See [SIM_TIMING_AND_RECOVERY.md](SIM_TIMING_AND_RECOVERY.md) for the simulation clock, camera FPS, and short scan-checked retreat behavior. Restart the existing simulator to use the changes:

```bash
bash ~/autonomy_ws/src/zane1234/autonomy_repo/tools/run_full_sim.sh
```
