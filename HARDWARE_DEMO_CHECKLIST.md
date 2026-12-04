# Hardware demo: supplied onboard MobileNet

This follows `src/context/section6.png` (Tasks 3.1–3.6) and `section7.png` (Tasks 3.1–4.3): camera and pretrained MobileNet on the robot; exploration, navigation and mission decisions on the laptop. No retraining or laptop detector is required by this procedure. These are checkout instructions, not a record of a successful hardware run.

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

Use a third sourced laptop terminal to start **only the mission manager**, with navigation/exploration still stopped:

```bash
ros2 run autonomy_repo mission_manager.py --ros-args \
  -p use_sim_time:=false -p explore_after_rudolph:=false \
  -p celebration_duration:=0.0
```

In Terminal 2, stop the label echo with Ctrl+C and monitor:

```bash
ros2 topic echo /mission_state --qos-durability transient_local
```

Acceptance sequence:

1. Sign: `stop_sign`, a 5.5-second hold, then `exploring` with the same sign still visible.
2. Captain America: `pedestrian` throughout a sustained presentation. Remove it; resume after three seconds without person reports. If it resumes with the toy still present, detection continuity fails, even if one frame recognized it.
3. Rudolph last: two accepted teddy-bear reports within five seconds produce `done`. Subsequent person reports must not resume the completed mission. Test empty scenes and the other props for false Rudolph completion too.

Restart the standalone mission manager to repeat Rudolph trials. Stop it before the full launch so there is only one mission manager and its find latch starts fresh. The stationary check validates detection-driven state transitions, not actual braking clearance.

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

The local course `camera.launch.py` starts `cam2image` and image transport, but does not explicitly provide calibration or the camera mounting transform. Check `/camera_info` and the image's optical-frame TF on the assigned robot. Without them, highlights can work while map paint reports “Waiting for camera calibration” or a transform error. Use measured calibration/mounting geometry, not the simulated camera pose. Prioritize the core mission if this calibration is unavailable.

## Last 10 minutes: complete rehearsal

Run the full sequence using the actual props and observe the camera labels and event log together. Record what failed: missed label, wrong label, late stop, missing TF, blocked navigation, or stale website. Passing our software tests does not establish hardware recognition or collision-free operation; the physical rehearsal is the final check. If Rudolph still changes between person/bird/teddy bear before confirmation, the model's recognition remains unresolved.
