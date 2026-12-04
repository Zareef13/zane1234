# Preparing before receiving the robot

For the documented Section 6/7 setup with MobileNet running on the robot, use [Hardware demo checklist](HARDWARE_DEMO_CHECKLIST.md). That is the primary demo procedure; the laptop detector below is an optional alternative, not a requirement.

The mission consumes ROS class reports, so it does not need to know the robot's processor model. Prepare and build this workspace and cache the detector weights now. Check the assigned robot's camera, ROS interfaces and inference rate at handoff. The simulation script's domain 96 and localhost-only setting are for isolation: **do not use `run_full_sim.sh` to control hardware**.

The pretrained model has no Rudolph class. `teddy bear` is the current mission proxy; a reindeer plush may instead produce `person`, `bird`, or no accepted label. The class topic carries only strings, with no box, score or object ID. The mission cannot establish that a new person report is the previously seen plush. Do not suppress all person reports or map every bird/person to Rudolph.

The updated full simulation finishes after a confirmed find, performs up to four seconds of celebration, and stays stopped. A traffic hold cancels that terminal celebration and completes the mission without motion. This fixes the post-find wait/resume loop; it does not improve recognition or solve confusion before confirmation. Explicit `explore_after_rudolph:=true` preserves continued exploration and traffic holds.

## Connect and inspect before enabling motion

On the laptop, source ROS and this workspace. Set the domain provided for the assigned robot, not a guessed number:

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
read -rp 'Assigned ROS_DOMAIN_ID: ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
ros2 node list
ros2 topic list -t
```

Check the actual camera topic with `ros2 topic info -v /image` (replace `/image` if necessary). This detector expects `sensor_msgs/msg/Image`, not compressed JPEG messages. Check `/scan`, `/odom`, `/tf`, `/map`, and the robot's velocity interface against the existing bringup instructions in [README](README.md). Camera connectivity alone does not establish navigation compatibility. Avoid starting duplicate SLAM, state, navigation or velocity publishers.

If the robot already publishes compatible `std_msgs/msg/String` class reports, use that detector and its actual node name. A Boolean-only detector cannot distinguish the three targets. Alternatively, run the prepared detector on your laptop, consuming the robot's camera. This avoids changing an unfamiliar robot's model installation. The local installed `asl_tb3_driver` must include this repository's class-output patch; complete [setup](MOBILENET_SIM.md#setup-on-another-computer-or-after-tmp-cleanup) beforehand.

## Optional laptop detector, with separate output topics

In a sourced terminal with the assigned domain and localhost-only disabled:

```bash
export TORCH_HOME=/tmp/detector-check-weights
read -rp 'Raw robot camera topic (for example /image): ' CAMERA_TOPIC
/tmp/detector-check-env/bin/python \
  "$(ros2 pkg prefix autonomy_repo)/lib/autonomy_repo/mobilenet_camera.py" \
  --ros-args -r __node:=mission_detector \
  -r /image:="$CAMERA_TOPIC" \
  -r /detector_class:=/mission_detector/class \
  -r /detector_bool:=/mission_detector/bool \
  -r /detector_image:=/mission_detector/image \
  -r /detector_metrics:=/mission_detector/metrics \
  -p use_sim_time:=false \
  -p "target_classes:=['stop sign', 'person', 'teddy bear']"
```

The `/tmp` environment and weight cache may disappear after reboot; recreate and test them before handoff. This is the same pretrained detector, not a custom Rudolph classifier. Separate topics prevent its reports from mixing with an onboard detector. These commands have been checked against the local launch/code interfaces; they have not been verified on the unassigned robot or its network.

In another sourced terminal on the same domain, keep navigation off while testing the real props:

```bash
ros2 topic echo /mission_detector/metrics
```

Metrics report accepted labels, confidence, source image timestamp and processing duration. `ros2 topic hz /mission_detector/metrics` measures processed-frame throughput; class-topic rate measures only positive reports and is not camera FPS. View `/mission_detector/image` in RViz with a best-effort Image display. Test the actual sign, Captain America toy and plush at approach distance, close range, oblique angles and partially cropped views, plus empty backgrounds. Check that messages are fresh and objects remain visible at the robot's camera height.

## Timing must match real-time inference

Current defaults: detector score strictly above 0.50; one accepted stop/person report triggers a stop; stop-sign hold 5.5 seconds; person hold releases after 3 seconds without a person report; Rudolph needs two reports within five seconds. All mission times use the node's clock. Use `use_sim_time:=false` on hardware.

For `N` equally spaced positive reports at rate `f`, the window must cover at least `(N - 1) / f`. The former five-report rule required about 7.52 seconds at one inference every 1.88 seconds, exceeding its 1.5-second window. The new two-report rule needs about 1.88 seconds between positive reports; a five-second window also accommodates one missed frame at that rate. Label flicker or slower inference can still prevent confirmation. The screenshot's 1881 ms is one frame's inference duration, not a measured hardware benchmark. Slow simulation time can conceal a confirmation window that is too short for hardware.

The reduced count admits less evidence than before and can increase false finds. Measure a real-time sequence before further adjusting the exposed `rudolph_confirm_count` / `rudolph_confirm_window` parameters. A wider window can accommodate slow inference but can also accumulate unrelated false positives: it does not prove identity. The person clear timeout can also expire between missed/slow detections; test a continuously present toy and its removal, not just one positive frame. Do not remove confirmation or lower confidence merely to make a demonstration pass.

If the actual plush cannot be distinguished reliably, a permitted distinctive marker with its own detector, or a custom classifier prepared and validated beforehand, is needed. Renaming a COCO label does not train a new class. Do not plan to establish reliable custom recognition from scratch in the final 40 minutes.

## Start the mission only after stationary checks

With robot bringup and mapping working, the optional laptop detector running, and the motion area ready:

```bash
ros2 launch autonomy_repo frontier_exploration.launch.py \
  use_sim_time:=false \
  detector_node:=/mission_detector \
  detector_class_topic:=/mission_detector/class \
  explore_after_rudolph:=false celebration_duration:=4.0 \
  lidar_guard:=true rviz:=true
```

This starts autonomous motion. Use `celebration_duration:=0.0` to finish immediately without dancing. For a compatible onboard detector, substitute its node and class topic; the defaults remain `/mobilenet_detector` and `/detector_class`.

Suggested handoff allocation: first 10 minutes for connectivity and interfaces; next 10 for stationary prop recognition and throughput; next 10 for slow approach, stop-sign hold and pedestrian removal checks; last 10 for a complete rehearsal. If stationary recognition fails, the mission-level fix cannot compensate for it.
