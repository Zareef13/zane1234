# Saving Christmas demo on Ubuntu

The simulation was rehearsed on Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress. Start with [Build and run](#build-and-run) if you already have the patched course workspace at `~/autonomy_ws`.

For camera-based object recognition rather than geometric test labels, see [the real MobileNet simulation test](MOBILENET_SIM.md).

## Set up a new workspace

Install ROS 2 Humble for Ubuntu 22.04. The ROS desktop install includes RViz. The Humble `ros_gz` packages bring in Gazebo Fortress. [ROS 2 installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) · [Gazebo and ROS setup](https://gazebosim.org/docs/fortress/ros_installation/)

```bash
sudo apt update
sudo apt install git ros-dev-tools ros-humble-desktop ros-humble-ros-gz \
  python3-numpy python3-scipy python3-pytest python3-opencv ros-humble-cv-bridge
```

Put a checkout of this repository on `zareef-final-demo` at `~/autonomy_ws/src/zane1234`. Clone the two course repositories beside it and use the revisions below. The simulator patch fixes the original stop sign in place and keeps the decorative signposts out of the lidar map. The driver patch adds class reporting and aligns the motor and camera launch with the demo.

```bash
mkdir -p ~/autonomy_ws/src
cd ~/autonomy_ws/src
git clone --branch zareef-final-demo https://github.com/Zareef13/zane1234.git
git clone https://github.com/StanfordASL/asl-tb3-utils.git
git clone https://github.com/StanfordASL/asl-tb3-driver.git
git -C asl-tb3-utils switch --detach 92b36ed1fd1c4c78df6f186930e2f7169131b1d9
git -C asl-tb3-driver switch --detach 726c40b75c69ebb92f590c149667a338129ab4c5
git -C asl-tb3-utils -c core.whitespace=cr-at-eol apply ../zane1234/patches/asl-tb3-sim.patch
git -C asl-tb3-driver apply ../zane1234/patches/asl-tb3-driver.patch
```

Run `sudo rosdep init` once on a machine where rosdep has yet to be initialized. Then install the package dependencies.

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src/asl-tb3-utils/asl_tb3_{lib,msgs,sim} \
  src/asl-tb3-driver src/zane1234/autonomy_repo --ignore-src -y
```

## Build and run

Build after switching to the demo branch or applying the patches.

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy_repo asl_tb3_sim --symlink-install
```

In **each terminal** used for simulation, source the workspace and set the same ROS domain and Gazebo partition.

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=saving_christmas_sim GZ_PARTITION=saving_christmas_sim
```

In **Terminal 1**, start the automatic City course with the Gazebo and RViz windows.

```bash
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py rviz:=true traffic_course:=true
```

- Gazebo shows the four signs, timed pedestrian crossings, and Rudolph in the far southwest corner. Expect a 5.5-second stop-sign hold and a pedestrian hold until the crossing clears.
- RViz shows the green route, the gold exploration goal, and blue shading on unknown pockets enclosed at the robot's scale.
- At `RUDOLPH FOUND`, the robot turns both ways in place. It then continues until reachable frontiers are exhausted. The launch terminal prints `Exploration complete` and `Mission complete`.

In **Terminal 2**, watch the mission state if you want to follow the run from the shell.

```bash
ros2 topic echo /mission_state --qos-durability transient_local
```

Press `Ctrl+C` in Terminal 1 to stop the simulator before starting another run. If Gazebo's window is absent, check that `DISABLE_GUI` is unset. If RViz stays empty, confirm that Gazebo is playing and that `ros2 topic echo /clock --once` and `ros2 topic info /map` show an active simulation in Terminal 2.

## Rehearse in the photographed arena

Use the same build and terminal setup, then choose the arena traced from the final demo photo and the three additional arena photos `IMG_2637` through `IMG_2639`.

```bash
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py \
  course:=demo_arena rviz:=true traffic_course:=true explore_after_rudolph:=false
```

This run finishes after the Rudolph signal and dance, as described in the handout. Set `explore_after_rudolph:=true` to continue testing coverage after the find.

The [handout photo](final%20project%20137A.pdf) and JPEGs show the oval marking around the potted roundabout, the curved planted islands, and the painted approaches to the crossings. The western lane runs outside the long planting bed from the zebra crossing to the north straight. The robot starts just west of that crossing and faces across it. The model also includes the rear lane behind the northeast bed and the open apron with the snowman. The 4.40 m × 3.66 m reference footprint, fence heights, and lane widths are estimated from the photos and the robot's apparent size.

Compare the recreated lane outlines in the [overhead Gazebo preview](docs/demo_arena_overview.jpg) and the [oblique Gazebo preview](docs/demo_arena_oblique.jpg). RViz shows the occupancy grid built live from lidar and SLAM.

[The arena world](autonomy_repo/worlds/demo_arena.sdf) holds the physical barriers and paint. [The traffic layout](autonomy_repo/worlds/demo_arena.traffic.json) holds the west-crosswalk spawn, the photographed stop sign on the east crossing, and the timed pedestrians. Rudolph sits in the open right-central bend between the northeast planting bed and the long curved island. The planting beds have been reshaped to leave two robot-sized lanes through the road network, including the central throat between the middle bed and the curved island. That throat is approximately 0.63 m wide; the other checked bottlenecks are approximately 0.55 m or wider. These are photo-based model estimates, not surveyed arena widths. The [lane layout](autonomy_repo/worlds/demo_arena.lanes.json) defines the painted centerlines and a nominal 0.27 m lane on each side for the 0.178 m-wide Burger. Geometry tests sweep a conservative robot envelope along both sides, including the bends. The current navigator still follows exploration goals; the paint and lane layout do not yet enforce keep-right driving.

If the demo was started as the `autonomy-demo` user service, use `systemctl --user stop autonomy-demo` before launching another copy in a terminal. `systemctl --user restart autonomy-demo` starts a fresh run with its current settings. The separate website service is `autonomy-dashboard`. Do not run two Gazebo servers in the same `IGN_PARTITION` / `GZ_PARTITION`: a new ROS launch can attach to an old world's clock and pose. The managed service stops its entire process group, including Gazebo's server and GUI children.

Traffic detections in this simulator are geometry-based test labels, not neural-network recognition of the rendered props. They require a forward 1.22 rad view and an unobstructed wall sightline. Defaults are `pedestrian_trigger_distance:=1.05`, `stop_detection_distance:=0.90`, and `rudolph_detection_distance:=1.20` metres from the robot center. Pedestrians appear earlier and the mission manager pauses on the first accepted person report, then waits for 3 seconds without a report before resuming. These defaults provide advance stopping room in the modeled approach; they are not a hardware stopping-distance guarantee. The sign mesh is lowered, reduced, and turned toward the approach so its red face is inside the road camera's view when the detection triggers. The sign uses its diffuse texture as an emissive map to remain readable under Gazebo lighting. [Camera verification at 0.90 m robot-center distance](docs/stop_sign_camera.png) uses the same camera height, pitch and field of view. The hardware detector still uses camera classification and does not estimate object distance.

From the repository root, run `python3 autonomy_repo/tools/generate_demo_arena_world.py` and then `python3 autonomy_repo/tools/generate_demo_arena_details.py` to regenerate the collision world and decorative mesh. Rebuild `autonomy_repo` to install those assets after editing them.

The arena now uses a seven-cell grid buffer even with the live lidar guard enabled; the former five-cell setting could plan too close to fences. The navigator favors extra space from walls and checks its stopping arc against each scan, using a 0.17 m base-center buffer and a 0.015 m turning body margin. Idealized 0.40 m corridors remain usable in regression tests; these buffers do not guarantee physical clearance under sensing and tracking errors.

## Rehearse USB-camera road perception in Gazebo

The camera mode adds an RGB sensor to the simulated robot and publishes `/image` and `/camera_info`. The same road detector can subscribe to the physical USB camera's `/image`. Its inputs are image pixels, not the known lane coordinates. It estimates connected dark asphalt, filters color patches by their shape and road support, and confirms them across frames with image-motion compensation. It highlights the accepted paint pixels. Hough segments remain in the JSON for compatibility but are no longer drawn as the overlay.

Build the current `asl_tb3_sim` and `autonomy_repo` first. The bundled simulator patch now also allows a custom robot SDF. New workspaces should apply that patch using the setup above; do not apply the whole patch twice to an already patched checkout. In this workspace the simulator launch is already updated.

**Terminal 1 — camera, arena, exploration and visualizers:**

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy_repo asl_tb3_sim --symlink-install
source install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=saving_christmas_sim GZ_PARTITION=saving_christmas_sim
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py \
  course:=demo_arena road_vision:=true traffic_course:=true \
  rviz:=true explore_after_rudolph:=false
```

**Terminal 2 — annotated camera view:**

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=saving_christmas_sim GZ_PARTITION=saving_christmas_sim
ros2 run image_tools showimage --ros-args -r image:=/road_markings/image
```

Yellow-filled patches show supported yellow paint; cyan-filled patches show supported white paint. Green traces stay within individual yellow patches, and magenta boxes mark possible crossing bars. The gray line marks the top of the processed lower 70% of the image. A patch needs evidence in the current frame and at least one of the previous two frames, so a new marking has a short confirmation delay. Feature tracking compensates for image motion where enough consistent tracks exist; lost paint is removed immediately. No line is drawn across an unpainted gap between dashes. [Example raw camera view](docs/road_camera.jpg) · [Example detector overlay](docs/road_markings.jpg) · [Before/after comparison](docs/road_markings_comparison.jpg).

Close the preview with `Ctrl+C`, then run this read-only check in Terminal 2 while Terminal 1 stays running:

```bash
python3 src/zane1234/autonomy_repo/test/check_road_vision.py --timeout 100
```

It checks image delivery, annotated output, camera intrinsics, source timestamps and nonempty paint observations, then saves images and JSON to `/tmp/road-vision-check`. It does not certify correct classification of every marking. If the camera is currently facing an unmarked surface, restart the arena for this startup check. For textual output use `ros2 topic echo /road_markings/status`; full pixel coordinates are on `/road_markings/observations`. For the raw image or color mask, replace the viewer topic with `/image` or `/road_markings/mask`.

The modeled camera uses 640 × 480 at 8 Hz, a 1.22 rad horizontal field of view, and a mount 0.08 m forward and 0.16 m above `base_link`, pitched down 0.35 rad. These are initial simulation assumptions, not measured USB camera calibration. Override `camera_height:=... camera_pitch:=...` at launch to check mount sensitivity. The optical transform and CameraInfo describe this simulated camera; the detector reports pixels; the dashboard can now project those observations onto its separate road-marking map layer.

This mode observes while the existing frontier navigator drives. It does **not** enforce lane keeping or use road paint to command stops. Stop signs, pedestrians and Rudolph still use the existing simulated detector; the physical object detector is not being validated by these camera tests. Road support is an appearance estimate for this dark-asphalt arena, not a depth or semantic model. The relative white-brightness threshold helps with shadows. Fences and plants are rejected when they lack road support, but ambiguous ground-level objects can still pass. Paint directly against a fence, very small distant markings, broad markings and fast turns can still be missed; uncertain regions are left unhighlighted. No road support means no paint highlight. Crosswalk output is a candidate heuristic, not a confirmed semantic label. Checks cover shadowed paint, fence/background rejection, dashed-line gaps, transient detections, camera motion, and a captured Gazebo image. A moving-camera run was also inspected and the final live image/calibration/overlay check passed. These checks do not establish accuracy across the whole arena or validate the real USB camera.

On hardware, with the existing camera bringup already publishing `/image`, run the same detector in the robot's ROS domain:

```bash
ros2 run autonomy_repo road_marking_detector.py --ros-args -p use_sim_time:=false
```

Use `ROS_LOCALHOST_ONLY=0` when viewing from another machine and the assigned robot domain, rather than simulation domain 93. Do not start Gazebo's camera bridge alongside the real camera. Images use reliable delivery with a depth of one to recover dropped large messages observed in this VM. If the hardware camera publisher is configured best-effort, set `-p best_effort_camera:=true`. This node publishes observations only and never publishes `/cmd_vel`. Match the physical camera mounting/intrinsics and validate detections on real road images before adding lane steering.

## Live website with camera and navigation data

The dashboard from commit `3c96393` is merged with the updated arena and camera work. There was one conflicted file, `autonomy_repo/CMakeLists.txt`; both sets of install entries were retained.

After building the merged package, start this in **Terminal 1**:

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to autonomy_repo asl_tb3_sim --symlink-install
source install/local_setup.bash
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=saving_christmas_sim GZ_PARTITION=saving_christmas_sim
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py \
  course:=demo_arena road_vision:=true traffic_course:=true \
  dashboard:=true rviz:=true explore_after_rudolph:=false
```

Open **http://localhost:8080** in your browser. [Live Gazebo desktop screenshot](docs/dashboard_live.png) · [Mobile layout](docs/dashboard_mobile.png). No second ROS process is needed for the website. Choose Raw camera, Road highlights or Paint mask from the camera selector. The optional Object detector view expects `/detector_image/compressed` from the physical robot detector; the scripted simulation's class detections do not create camera bounding boxes.

Below the camera, the page shows the SLAM map, driven trail, planned and smoothed routes, current exploration goal, enclosed-unknown overlays, lidar, commanded and odometry velocities, road detection counts and crossing candidates. Open **Sources, timestamps and full observation data** for calibration, IMU, transforms, battery if published, and message age. **Download current data** saves the current JSON snapshot. Unavailable sources remain labeled unavailable; camera images are not fabricated. White road candidates and crossings still have the perception limitations described above.

For another laptop on the same network, add `dashboard_host:=0.0.0.0` and open `http://<Ubuntu-IP>:8080` there. The browser uses HTTP, so it does not need ROS or the ROS domain settings. `dashboard_port:=8081` selects a different port in both simulator and hardware launch files.

### Road-marking map layer

Mission control and the event log appear above the camera and live map. Camera and map sit side by side on desktop and stack on phones. The map automatically fits the entire arena when the map or window changes, with no zoom or pan controls. **Save map image** exports the current view. Toggle Road paint, Routes, Driven trail, Unknown pockets and Camera window independently. Click a paint cell to see its class, coordinates, observation count and age.

Yellow paint, white paint with a cyan outline, and magenta crossing candidates are built from camera observations—not from the known arena lane file. The dashboard uses CameraInfo intrinsics/distortion and the optical-frame transform at the **image timestamp** to intersect camera rays with a flat ground plane. It rejects grazing/distant rays, mismatched image calibration, missing timestamped transforms, unknown/occupied cells and projections through mapped walls. No current-pose fallback is used for old images.

Points are projected into map coordinates using both camera-to-odom and map-to-odom transforms at the image timestamp. Old paint stays anchored in the map when later odometry corrections arrive. Samples use a 3 cm grid and associate with existing same-color evidence within 4 cm, counting each image only once per matched cell. Separate colors and more distant markings remain separate. On a return view more than 60 degrees from the original view, distributed yellow-paint shapes can register a translation of at most 10 cm, only with sufficient overlap and a substantially lower residual. Straight patterns only adjust perpendicular to the line, preserving dash gaps. Ambiguous nearby matches wait for more evidence instead of accumulating another line. This is a bounded association heuristic, not guaranteed localization or pose-graph optimization. The detector also reports sampled, eroded dark-asphalt interiors: four contradictory clear-road observations spanning at least 0.75 ROS seconds can retire an old ghost. Clearing is limited to visible known-free ground within 1 m, with a margin around current paint; missing detections alone never clear the map. These conservative bounds can still miss or misassociate very close markings. Faint cells are tentative; solid cells have at least three distinct image observations spanning 0.25 ROS seconds. Counts describe repeated evidence, not a probability or proof of correct classification. One frame cannot confirm itself by containing many pixels. The map holds up to 16,000 cells, removes tentative cells after 8 ROS seconds, and expires repeatedly observed cells 600 ROS seconds after their last sighting. Simulation-time resets and calibration/projection-setting changes clear the layer. Browser refreshes retain the current run’s accumulated layer. A simulation-clock rewind or a new exploring mission after completion clears the trail, event history, mission counters and road layer automatically. The dashboard also clears old dynamic transforms and restores static camera mounts so projection resumes in the new run. Restarting the dashboard begins fresh recording; it does not reconstruct earlier camera observations.

The layer begins collecting when the updated dashboard starts. It cannot reconstruct road markings from images seen before it started. Start a new camera-enabled demo run with `dashboard:=true` to collect markings across the full explored route. [Live semantic-map screenshot](docs/dashboard_semantic_map.png) · [Mobile map controls](docs/dashboard_semantic_mobile.png).

This is a visualization layer; road markings do not change the occupancy grid or command lane following. It assumes a flat road at `road_ground_z=0.0` in odom and uses a default `road_projection_range=0.9` m. These are dashboard node parameters, configurable with ROS parameters. Hardware needs measured camera mounting transforms and matching CameraInfo; a USB image alone is insufficient. SLAM drift, false paint detections and nonrigid loop-closure changes can still misplace markings. This does not optimize landmarks against the full SLAM pose graph; large or nonrigid loop closures may still require rebuilding the road layer. Existing event pins indicate the robot's position at the event, not the object's surveyed location.

In **Terminal 2**, you can verify the live website and save its camera views:

```bash
cd ~/autonomy_ws
python3 src/zane1234/autonomy_repo/test/check_dashboard.py \
  --url http://127.0.0.1:8080 --timeout 90
```

The check reads data only and expects the camera-enabled simulator, exploration and dashboard from Terminal 1. It waits for map/route/sensor data, checks each of the three simulated image views, and saves a JSON snapshot and camera JPEGs in `/tmp/dashboard-check`. It does not validate mission completion or physical driving safety. Use `Ctrl+C` in Terminal 1 to stop the launch. The dashboard never publishes `/cmd_vel` or navigation goals.

## Run the scripted rehearsal

Use the same terminal setup as above. Start a fresh run in **Terminal 1** with scripted detections and the two windows visible.

```bash
unset DISABLE_GUI
INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py rviz:=true
```

In **Terminal 2**, start the check. It controls when the simulated detector sees the sign, pedestrian, and Rudolph and verifies the stop, restart, dance, and completion.

```bash
python3 src/zane1234/autonomy_repo/test/rehearse_demo.py
```

For a headless scripted rehearsal, start Terminal 1 with `DISABLE_GUI=1 INSIDE_VM=1 ros2 launch autonomy_repo demo_sim.launch.py`. To run the unit tests from the workspace root, use `python3 -m pytest src/zane1234/autonomy_repo/test -q`.

## Operate the physical robot

Apply the bundled driver patch to the pinned driver checkout on the robot and rebuild `asl_tb3_driver`. Use fresh terminals with the assigned robot `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=0`. Bring up the base and camera and check that `/odom` is active and the base subscribes to `/cmd_vel` with `geometry_msgs/msg/Twist` before starting autonomy. Check that the camera publishes `stop sign`, `person`, and `teddy bear` on `/detector_class` with the real props. [Hardware commands and diagnostics](README.md#run-it-on-the-robot)
