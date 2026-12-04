# Hardware vision checks without the robot

For the subsequent 66-case size, slant, occlusion, blur and lighting test, see
[the stop-sign stress-test report](STOP_SIGN_STRESS_TEST.md).
For the 87-case test of three similar shieldless Captain America figures as
`person`, see [the pedestrian-toy report](CAPTAIN_AMERICA_STRESS_TEST.md).
The subsequent [159-case partial-view report](CAPTAIN_AMERICA_PARTIAL_VIEWS.md)
documents frequent failures when only legs or smaller body fragments are visible.

The default Gazebo detector is a **geometry-based test double**. Select the new [real MobileNet simulation mode](MOBILENET_SIM.md) to run the actual driver on rendered camera images. The default geometric mode’s 0.90 / 1.05 / 1.20 m distances are not hardware detection distances.

## Current repository settings

| Target | Required model label | Model score | Confirmation | Reaction | Simulator distance |
|---|---|---|---|---|---|
| Stop sign | `stop sign` | strictly greater than 0.50 | 1 accepted detection | Hold 5.5 s, then continue | 0.90 m |
| Captain America toy / pedestrian | `person` | strictly greater than 0.50 | 1 detection in 1.0 s | Pause immediately; resume 3.0 s after last report | Appears within 1.05 m |
| Rudolph | `teddy bear` | strictly greater than 0.50 | 5 detections in 1.5 s | Record find; celebration / completion depends on launch settings | 1.20 m |

The threshold is shared across all three classes. The mission manager sets `/mobilenet_detector`'s `threshold` and `target_classes`. Configure `detector_threshold` on the mission manager rather than relying on a detector setting that startup can overwrite. A model score is not a calibrated probability of correctness, and there is no measured recall/sensitivity percentage for these props.

The simulator also checks a forward 1.22 rad (~70 degree) horizontal view and wall occlusion. The hardware sees whatever lies within its actual camera image; it has no metric distance gate and no rule that stops at a detected crosswalk line. A stop sign rearms only after it has been absent for 1.5 s, at least 3 s have passed since the hold ended, and the robot has moved at least 1 m from the stop position. Without pose data it instead uses a 10 s fallback after the hold.

The actual pedestrian is a **Captain America toy**, and Rudolph is a **reindeer plushie**. The general COCO `person` and `teddy bear` classes do not guarantee either recognition. Do not infer those capabilities from the simulated labels.

## What was checked on this computer

On 2026-12-04, the offline check used PyTorch 2.5.1, torchvision 0.20.1, and the official `SSDLite320_MobileNet_V3_Large_Weights.COCO_V1` checkpoint. This is the same model/checkpoint choice as the driver's `pretrained=True`, with the same RGB `[0,1]` tensor input. The robot's installed library versions and processing speed remain unverified.

| Input | Highest returned stop-sign score | Accepted at 0.5? |
|---|---:|---|
| Gazebo sign camera check (`docs/stop_sign_camera.png`) | 0.34018 | No |
| Whole real arena photo (`IMG_2637.jpeg`, EXIF orientation applied) | No stop-sign candidate returned | No |
| Crop of that photo, then rotated upright | 0.05896 | No |
| Illustrative positive-control stop sign (`test/frames/stop_sign.jpg`) | 0.99474 | Yes |

The crop was `(3400,2400,4600,3500)` in the original 5712×4284 photo, rotated clockwise 90 degrees. It tests apparent object size/viewpoint, **not a known distance**. None of these images validates the Captain America toy or the actual reindeer plushie. The illustrated dashboard fixtures are controls, not real-world validation data.

Observed CPU inference times were about 1.2–3.6 s/image while Gazebo was running. This is a VM measurement, not the robot's speed. At that rate the previous stop-sign rule (3 reports in 1 s) and the current Rudolph rule (5 reports in 1.5 s) cannot collect enough reports. The relevant rate is **successful processed detections per second**, not raw camera FPS. Three stop reports span two frame intervals; five Rudolph reports span four. Measure inference, dropped frames, and confirmation delay on the actual robot before choosing temporal windows or speed.

Before the stop-rule change, the **actual-driver + actual-mission-manager ROS replay** held the recognized positive-control image for 12 seconds, then blank frames for 7 seconds. It received **7 `stop sign` reports**, 1.239–2.747 seconds apart, but the mission stayed `exploring`: none of the reports could form a group of three within the 1-second window. The separate 16 decision-rule tests pass when supplied timely detections. This isolates a concrete local throughput/confirmation mismatch; it does not establish the unavailable robot's throughput.

Saved measurements: [image scores](docs/hardware_vision_image_results.json) and [ROS replay events](docs/hardware_vision_replay_results.json). These saved measurements describe the original 3-report stop rule; they are retained as failure evidence.

## Stop-rule change after the throughput check

The default `confirm_count` is now **1**, so the first accepted `stop sign` report starts the hold. The shared model threshold remains strictly greater than 0.50, the stop hold remains 5.5 s, and the existing rearming conditions remain in force. This favors responding to a recognized sign even at low inference rates, at the cost of possible unnecessary stops from individual false detections. The 1-second window remains configurable but no longer requires multiple stop reports. Pedestrian and Rudolph confirmation settings are unchanged.

ROBOTIS lists Raspberry Pi 4 as the current standard TurtleBot3 onboard computer, with older models using earlier boards: [official overview](https://emanual.robotis.com/docs/en/platform/turtlebot3/overview/) and [specifications](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/). This customized ASL repository does not establish the actual robot's CPU model. Its camera launch starts the detector on the computer running that launch, and the detector uses CUDA when available, otherwise CPU. Bringup also starts SLAM. These facts do not establish a frame rate; the observed replay failure is the reason for removing the default multi-report stop requirement.

The updated actual-driver replay passed: it received 6 stop-sign reports, entered `stop_sign`, and returned to `exploring`. Mission-manager logs showed a 5.501-second hold; monitor callback timestamps can lag under CPU load. All 17 mission-rule tests passed, including a slow-report regression and repeat-sign suppression. The replay emitted a ROS teardown warning after saving its result. [Updated replay summary](docs/hardware_vision_single_report_results.json). This verifies software response to the illustrative positive control, not actual-prop recognition or braking.

Existing mission-manager processes retain their loaded settings. For a running mission manager, apply `ros2 param set /mission_manager confirm_count 1` from a terminal sourced into that robot's ROS domain. New launches use the updated default once this code is deployed. Verify with `ros2 param get /mission_manager confirm_count`.

## Repeat the image recognition check

The temporary environment created in this session is `/tmp/detector-check-env`, and weights are under `/tmp/detector-check-weights`. It will not necessarily survive a reboot. On another machine, create a venv and install matching torch/torchvision CPU wheels using the official PyTorch instructions; the commands below assume an environment already containing those libraries and Pillow.

```bash
cd ~/autonomy_ws/src/zane1234
TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/check_object_images.py /path/to/actual-prop.jpg \
  --output /tmp/my-prop-check
```

The tool saves all target scores, acceptance at 0.3/0.5/0.7, and annotated images. Orange boxes are below the selected threshold. This sweep does not automatically choose a threshold or measure recall. Test empty/background scenes as well as the target. Lowering the shared threshold can also increase false person pauses or false Rudolph completion.

## Replay through the actual ROS detector and mission manager

This uses the driver source itself, publishes RGB images to `/image`, observes `/detector_class`, `/mission_state`, and `/pause_navigation`, and runs no navigator/base. It overrides the subprocess's ROS domain to **194** and localhost only; it does not join the Gazebo demo on domain 93. Use the venv with system site packages and source ROS so `rclpy`, `cv_bridge` and workspace messages are available.

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export TORCH_HOME=/tmp/detector-check-weights ROS_LOG_DIR=/tmp/hardware-vision-replay
/tmp/detector-check-env/bin/python \
  src/zane1234/autonomy_repo/test/check_hardware_vision.py \
  src/zane1234/autonomy_repo/test/frames/stop_sign.jpg \
  --hold 12 --clear 7 --expect-state stop_sign --output /tmp/hardware-vision-replay.json
```

With `--expect-state`, failure to reach that state returns exit status 2 after saving the report. The original 3-report rule failed this check on the measured VM. The current default accepts the first stop-sign report; use this command to check that the real-model pipeline reaches `stop_sign`.

Use `--driver /path/to/asl-tb3-driver/scripts/detector.py` for another checkout. The default image is a positive control. Replace it with a camera image of the real target for a more relevant test. The replay holds the image, then publishes blank gray frames to test disappearance. Timers use actual wall time; it does not invent extra detections or speed up the model to pass confirmation.

A still-image replay tests software wiring and timing on this computer. A recorded approach and stationary clearance clip from the actual USB camera is needed to test changing scale, exposure, blur, action-figure visibility, and reindeer appearance. A phone clip from roughly robot-camera height can reveal obvious failures today, but different optics and exposure still leave a gap. Physical stopping clearance also depends on control latency and braking; neither this replay nor a classifier confidence score proves it.

Before driving tomorrow, check the actual props with the robot stationary, verify all target labels and processed frame rate, and measure the first reliable detection distance with a ruler. Then test slow approaches. Confirm the robot is running the current mission rules and bundled driver patch; this repository cannot verify code installed on an unavailable robot.
