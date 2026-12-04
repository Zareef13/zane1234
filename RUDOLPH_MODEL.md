# Rudolph plush in Gazebo

Rudolph now uses an original 3D approximation of the user's supplied front and rear photos: a long brown plush body, four splayed legs with dark hooves, cream chin/chest/belly/tail, black eyes, red nose, red bow and branched red fabric-style antlers. The fur texture is procedurally generated; this is not a photograph pasted on a plane or a scan of the toy.

The model replaces the old three-shape placeholder in the traffic scene at the existing right-central Rudolph position `(4.0, 1.47)`. It is static, with collision boxes around the main body/head/legs/hooves, and is visible to the camera and lidar. Native SDF geometry plus the included fur texture requires no asset downloads.

**Assumed dimensions:** approximately 0.38 m nose-to-tail, 0.23 m across the feet and 0.32 m to the antlers. These are model choices, not measurements of the user's toy. The front faces -X, feet rest at Z=0. Adjust the generator when physical measurements are available. The source listing was inaccessible; the user's subsequent two photos are the design reference.

## Preview with one terminal

The shortest command with all required environment settings included is:

```bash
bash ~/autonomy_ws/src/zane1234/autonomy_repo/tools/preview_rudolph.sh
```

Press Ctrl+C in an existing preview terminal before running it. This wrapper sets the isolated ROS/Gazebo domain, camera transport profile and software rendering, and opens both Gazebo and RViz. It uses the same detailed settings below.

Stop the previous simulation first. This uses the already prepared local inference environment; installation instructions are in [MOBILENET_SIM.md](MOBILENET_SIM.md).

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=mobilenet_camera_check_96 GZ_PARTITION=mobilenet_camera_check_96
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/zane1234/autonomy_repo/configs/vision_fastdds.xml"
export TORCH_HOME=/tmp/detector-check-weights
export INSIDE_VM=1
unset DISABLE_GUI
ros2 launch autonomy_repo mobilenet_sim_test.launch.py \
  detector_python:=/tmp/detector-check-env/bin/python \
  preview_rudolph:=true camera_pitch:=0.0 \
  dashboard:=true dashboard_port:=8081 rviz:=true
```

Open **http://localhost:8081**, enable raw/detector camera views, and inspect the model in Gazebo. No Terminal 2 is needed for the preview. It keeps the robot and Rudolph stationary; the level camera lets you inspect the antlers. This preview does not start mission logic. The website may therefore say `waiting` and show zero mission time while its camera feed is live; the robot intentionally does not drive. Do not enable `preview_person` simultaneously.

## Test actual recognition and mission logic

Start Terminal 1 with both previews false and the normal downward camera (`camera_pitch:=0.35`). In a second terminal, use the same ROS environment/domain/profile, then:

```bash
cd ~/autonomy_ws
python3 src/zane1234/autonomy_repo/test/check_gazebo_mobilenet.py \
  --rudolph-sdf "$PWD/src/zane1234/autonomy_repo/worlds/rudolph/model.sdf" \
  --cases empty_before rudolph_near rudolph_far rudolph_slanted empty_after \
  --output "$PWD/artifacts/rudolph-test-$(date +%Y%m%d-%H%M%S)" \
  --frames 4
```

This observes the actual driver's `teddy bear` label at a score strictly above 0.50 and the actual mission manager, which now requires two accepted reports within five simulation seconds (formerly five within 1.5). Previously recorded results used the former confirmation settings; this timing change is covered by rule tests, not a new visual-recognition trial. An attractive or recognizable-to-humans model does not guarantee the COCO network will classify it correctly. Tests of this model do not validate the real plush or hardware inference speed.

The moving `demo_sim.launch.py` with `traffic_course:=true` uses this model automatically unless `rudolph_sdf:=...` overrides it. Use `detector_backend:=mobilenet` for actual camera inference; the default geometric backend remains a behavior rehearsal.

## Files

- `autonomy_repo/worlds/rudolph/model.sdf` — model geometry/materials/collisions.
- `autonomy_repo/worlds/rudolph/fur.png` — original deterministic procedural texture.
- `autonomy_repo/tools/generate_rudolph_model.py` — editable dimensions and shapes; run with Python to regenerate both files.

## Measured recognition of the completed model

The final run used the brown fur texture successfully. An earlier run started before the texture installation finished; those earlier white-body renders are not used for these results. Default camera pitch was 0.35 rad downward, and the score threshold remained strictly above 0.50.

| View | Frames with only the correct target label | Teddy-bear score range | Mission states |
|---|---:|---:|---|
| rudolph_near | 15/15 | 0.941–0.984 | exploring, done |
| rudolph_far | 0/16 | 0.000–0.326 | exploring, pedestrian |
| rudolph_slanted | 16/16 | 0.977–0.991 | exploring, done |

The close case is at 0.6 m, far case at 1.2 m, and angled case at 0.9 m with 45° yaw. In the far case, the detector incorrectly reported `person`, causing a pedestrian hold instead of finding Rudolph. Empty scenes before/after produced no accepted targets. These are repeated static rendered frames, not measured real-world detection rates. The real plush and hardware throughput remain unvalidated.

[Camera test views](docs/rudolph_3d_views.jpg) · [Full report](docs/rudolph_3d_results.json) · [Level-camera preview](docs/rudolph_3d_preview.jpg).
