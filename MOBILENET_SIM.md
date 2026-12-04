# Real MobileNet tests in Gazebo

## Full autonomous demo — one terminal

To run the entire arena mission, stop any existing preview/demo with Ctrl+C, then run:

```bash
bash ~/autonomy_ws/src/zane1234/autonomy_repo/tools/run_full_sim.sh
```

This opens Gazebo and RViz, serves the website at **http://localhost:8081**, and starts SLAM, navigation, frontier exploration, traffic props, the actual MobileNet camera detector, road-marking overlays, and mission logic. The robot starts exploring automatically. The new 3D pedestrian and Rudolph assets are used. No scenario harness or second terminal is required.

Stop-sign and pedestrian reactions depend on actual accepted camera detections, so missed detections remain possible. The existing mission maps `teddy bear` to Rudolph; it is a proxy, **not a trained Rudolph class**. The wrapper now finishes after a confirmed find and the configured four-second celebration. A person or stop-sign hold during that celebration cancels the remaining dance and completes the mission while staying stopped. Later label changes cannot restart it. Startup/movement and individual perception cases have been checked; this is not a claim that a complete mission succeeds reliably with the current detector.

The wrapper supplies the isolated domain/partition, DDS camera settings, model-cache path and VM rendering settings. Extra ROS launch arguments can be appended: `explore_after_rudolph:=true` restores the mapping sweep after finding Rudolph, including pedestrian holds when the detector reports a person. This option can still encounter the plush/person confusion. Restart the launcher to apply the new default.

For an unknown assigned robot, see [Hardware handoff](HARDWARE_HANDOFF.md). In particular, Rudolph now requires two accepted reports within five seconds, but simulator timing does not establish real-camera throughput or reliable recognition.

The arena now uses `clearance_window:=7` (formerly 5 when the scan guard was enabled), a 0.17 m base-center scan buffer and a 0.015 m turning body margin. Restart the simulation to apply these changes. Regression tests retain passage through an idealized 0.40 m corridor; moving clearance still needs a fresh rehearsal.

The sections below cover controlled stationary tests and model previews.

The default pedestrian is now a [three-dimensional humanoid toy](3D_PEDESTRIAN.md). Add `preview_person:=true` to the stationary launch to see it continuously without Terminal 2. Leave that option false for automated tests.

This mode sends **Gazebo RGB images → the installed TurtleBot driver's SSDLite320 MobileNet V3 → `/detector_class` → the actual mission manager**. Geometry does not publish detections in this mode. The default `demo_sim` backend remains `geometry` for behavior rehearsals.

The controlled test uses a stationary robot in the arena's clear straight lane at `(0.70, 3.28)`, facing +X. It creates targets at known positions, saves the exact images used for inference, and checks recognition and mission-state transitions. It does not test braking, navigation, or physical stopping clearance.

## Earlier photo-card results on 2026-12-04

The earlier **photo-card** 13-scenario live run completed: **6 scenarios passed and 7 failed** the recognition/state criteria. Exit 2 was expected from those failures, not an infrastructure failure. The detector is **not robust enough to rely on legs-only, distant, or strongly slanted views** with these assets and settings.

| Scene | Matching inference frames | Target score range |
|---|---:|---:|
| empty_before | 4/4 | 0.000–0.000 |
| stop_near | 4/4 | 0.976–0.991 |
| stop_mid | 0/4 | 0.373–0.435 |
| stop_far | 0/4 | 0.136–0.184 |
| stop_slanted | 0/4 | 0.187–0.211 |
| person_near | 4/4 | 0.818–0.840 |
| person_mid | 4/4 | 0.784–0.841 |
| person_far | 0/4 | 0.190–0.227 |
| person_slanted | 1/4 | 0.434–0.500 |
| person_oblique | 0/4 | 0.079–0.094 |
| person_legs | 0/4 | 0.197–0.218 |
| person_partial | 4/4 | 0.533–0.585 |
| empty_after | 4/4 | 0.000–0.000 |

Scores in the table are rounded; one slanted-person score was only just above 0.50. For empty scenes, “matching” means no target label was accepted; the displayed zero is not an object score. No unexpected target labels were accepted in the 52 sampled frames. The close sign resumed with the sign still present after **5.599 simulation seconds**. The close pedestrian remained paused through the additional visibility check and resumed **3.094 simulation seconds after its final person report**, following prop removal.

Measured inference plus annotation/publication took **1.03–2.25 wall seconds/frame**, median **1.70 s**, on this VM. Those timings are not TurtleBot benchmarks.

[Camera examples](docs/gazebo_mobilenet_examples.jpg) · [Full recorded results](docs/gazebo_mobilenet_results.json). The local run's complete gallery is `~/autonomy_ws/artifacts/gazebo-mobilenet-clear-lane/index.html`. Rudolph recognition and hardware stopping clearance remain untested.

The separate 55-wall-second moving-launch smoke check received 22 real inference records, 22 annotated frames, 753 robot poses, and nonzero navigation commands. The robot moved about 0.65 m from its initial pose, with exactly one `/detector_class` publisher (`mobilenet_detector`). A follow-up with road vision enabled returned HTTP 200 and JPEG images for raw, detector, and road-overlay dashboard cameras. This is a startup/movement check, not an end-to-end arena success claim. [Smoke-test record](docs/gazebo_mobilenet_navigation_smoke.json).

The package builds, and 90 unit/regression tests passed across the suite and targeted reruns. Live checks also caught and fixed an OpenCV annotation buffer error, imported-model entity naming, and camera transport compatibility.

## Run now on this workspace: two terminals

The inference environment and weights have already been prepared on this computer. The 3D pedestrian model is included in the repository. The `/tmp` Python environment and weights may disappear after a reboot; see setup below.

**Terminal 1 — Gazebo, real detector, and dashboard:**

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=mobilenet_camera_check_96 GZ_PARTITION=mobilenet_camera_check_96
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/zane1234/autonomy_repo/configs/vision_fastdds.xml"
export TORCH_HOME=/tmp/detector-check-weights
unset DISABLE_GUI
ros2 launch autonomy_repo mobilenet_sim_test.launch.py \
  detector_python:=/tmp/detector-check-env/bin/python \
  dashboard:=true dashboard_port:=8081
```

For software rendering in a VM, add `export INSIDE_VM=1`. For headless Gazebo, set `export DISABLE_GUI=1` instead of unsetting it. Open **http://localhost:8081** and enable the raw/detector camera panels. The robot stays stationary intentionally.

**Terminal 2 — run the controlled scenarios:**

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=mobilenet_camera_check_96 GZ_PARTITION=mobilenet_camera_check_96
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/zane1234/autonomy_repo/configs/vision_fastdds.xml"
python3 src/zane1234/autonomy_repo/test/check_gazebo_mobilenet.py \
  --output "$PWD/artifacts/gazebo-mobilenet-check-$(date +%Y%m%d-%H%M%S)" \
  --frames 4 --behavior-checks
```

Use `--quick` for empty → close stop sign → close toy → empty. A full run also tests 0.9/1.4 m targets, 45° and 70° views, upper-body occlusion leaving legs visible, and partial side occlusion. Distances are forward ground-plane distances from the nominal camera X position, not estimated distances from MobileNet. With `--behavior-checks`, the close sign remains present through the 5.5 simulation-second hold; the close pedestrian remains present for a further 3.5 simulation seconds and is then removed to check the 3-second clear interval.

The output directory contains `report.json`, an `index.html` gallery, and source camera frames. Exit **0** means all selected checks passed; **2** means recognition or behavior failures were recorded; **1** means a test infrastructure error. Failures are useful results—do not lower the score threshold just to make the test green. Stop Terminal 1 with Ctrl+C after the harness finishes. Restart the launch for a clean run after interruption.

## What is being tested

- Same driver inference, RGB preprocessing, COCO classes, and strict **score > 0.50** acceptance as the local hardware-driver checkout.
- Actual `/detector_class` output and the actual mission manager's pause/state publications; no manually injected positive labels.
- A fresh mission manager for each case, so an already-served sign cannot contaminate the next case.
- At least four processed frames per case, requiring 75% matching frames and the expected mission state. These repeated, mostly static frames are a regression check, **not an independent statistical estimate of real-world recall**.
- Per-frame scores, boxes, image timestamps, processing duration, label events, and mission events in JSON.
- A sole real detector publisher and no pre-existing mission manager or velocity publisher. Use only the dedicated stationary launch for this harness.

The default is now a **3D humanoid toy**, assumed to be 0.30 m tall. The earlier results above used a **flat photo card of a similar shieldless toy**. To repeat those earlier tests, explicitly pass `--pedestrian-sdf "$PWD/artifacts/mobilenet-sim-props/captain/model.sdf"`. Neither asset is a measured replica of your physical toy. At close range the downward-looking camera may crop its head. Camera defaults are 640×480, 1.22 rad horizontal FOV, 0.16 m above `base_link`, and 0.35 rad downward pitch; these are simulation settings, not measured USB-camera calibration. Restart Terminal 1 with `camera_pitch:=0.0` or a measured height/pitch and rerun into a new output directory to compare framing.

The traffic scene now includes a [3D Rudolph plush model](RUDOLPH_MODEL.md) based on the user’s photos. **The default harness run still does not test Rudolph.** Add `--rudolph-sdf /absolute/path/model.sdf` to test a textured model made from a photo of the actual plushie. This adds near, far, and slanted cases and requires the actual `teddy bear` class and mission completion. A generic brown simulator object is not evidence that MobileNet recognizes the reindeer.

All mission timing here uses simulation time. A slow-running simulation gives the CPU more wall-clock time per simulated second. Therefore passing temporal confirmation in Gazebo does not establish adequate hardware throughput. Inspect processing times and repeat real-time camera/replay tests before relying on the current Rudolph rule of two reports in five seconds. This replaces five reports in 1.5 seconds to accommodate slow CPU inference; fewer reports can increase false finds. Missing a visible pedestrian for three seconds can release the current mission hold; partial-view misses are consequential.

## Setup on another computer or after `/tmp` cleanup

First complete the patched ROS workspace setup in [UBUNTU_DEMO.md](UBUNTU_DEMO.md). The updated driver patch includes the OpenCV contiguous-image fix needed to publish annotated detections. Do not reapply a full patch to an already patched checkout without checking its state.

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select autonomy_repo --symlink-install
python3 -m venv --system-site-packages /tmp/detector-check-env
/tmp/detector-check-env/bin/python -m pip install 'numpy<2' 'torch==2.5.1' 'torchvision==0.20.1' pillow
```

On x86 machines, a compatible CPU-only PyTorch wheel can avoid downloading unused CUDA dependencies. The tested local machine is aarch64. The first detector startup downloads the COCO weights into `TORCH_HOME`; allow extra startup time. Check that this interpreter can import `rclpy`, `cv_bridge`, `torch`, and `torchvision`.

Optional: create the earlier public-photo stand-in (source attribution is in `docs/captain_america_test_sources.json`):

```bash
cd ~/autonomy_ws
python3 - <<'PY'
import json
from pathlib import Path
from urllib.request import urlretrieve
source = json.loads(Path('src/zane1234/docs/captain_america_test_sources.json').read_text())[0]
out = Path('artifacts/captain-america-stress/sources')
out.mkdir(parents=True, exist_ok=True)
urlretrieve(source['image_url'], out / source['file'])
PY
python3 src/zane1234/autonomy_repo/tools/make_vision_prop.py \
  artifacts/captain-america-stress/sources/figure_marble.jpg \
  --crop 180 10 385 538 --height 0.30 \
  --output artifacts/mobilenet-sim-props/captain
```

For your own prop, use a tightly cropped upright photo, its measured height, and a different output directory. Generated SDFs contain absolute texture/mesh paths: regenerate after moving them or on your friend's machine.

The opt-in Fast DDS profile allocates a 16 MB shared-memory segment and retains UDP discovery. Combined with best-effort, depth-one camera delivery, it improved delivery of the 921,600-byte raw RGB images on this VM. Use the same profile in both terminals. It changes neither the neural network nor thresholds.

## Explore with actual vision

After stopping the stationary test, replace Terminal 1's launch command with:

```bash
ros2 launch autonomy_repo demo_sim.launch.py \
  course:=demo_arena detector_backend:=mobilenet \
  detector_python:=/tmp/detector-check-env/bin/python \
  traffic_course:=true road_vision:=true dashboard:=true dashboard_port:=8081 rviz:=true
```

Do **not** run the stationary scenario harness against this moving launch. Watch the dashboard and `/mission_state` instead. Scene controls move to `/sim_scene`; `/mobilenet_detector` is the real model. Scene geometry still schedules pedestrian appearances, but it supplies no accepted detection labels. Custom photo cards have one viewing face; arbitrary approaches may see their back. Use measured 3D props or multi-view assets for stronger route tests. The default Rudolph is now the bundled 3D plush approximation; use `rudolph_sdf:=...` to substitute another asset. Neither appearance nor geometric rehearsal establishes neural recognition.
