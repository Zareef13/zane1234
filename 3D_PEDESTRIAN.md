# Three-dimensional pedestrian in Gazebo

The default pedestrian is now an original **30 cm 3D humanoid toy**, with a blue suit, red boots and gloves, separate legs and arms, a face and helmet, and a white chest badge. It has no shield. It is built from native Gazebo geometry, so side/back views show a solid body rather than a photograph turning edge-on.

The asset is `autonomy_repo/worlds/pedestrian/model.sdf`. It includes physical collision boxes and is visible to lidar. It is a static figure: the traffic scene places/removes it at crossings, rather than animating a walking person. Height is assumed, not measured from the user's physical toy. Recognition of this stylized model does not validate the real figure.

## See it with one terminal

Stop the previous test launch with Ctrl+C before starting this. The inference environment and weights below are already available on the current workspace; setup after `/tmp` cleanup is in [MOBILENET_SIM.md](MOBILENET_SIM.md).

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
  preview_person:=true camera_pitch:=0.0 dashboard:=true dashboard_port:=8081
```

Open **http://localhost:8081** and enable raw/detector cameras. The robot and figure stay stationary, with the figure 0.6 m forward of the nominal camera X position. The level camera in this preview makes it easier to inspect the whole figure. The scenario tests retain the usual downward camera angle unless you override it. The preview shows recognition; it does not start the mission manager. No Terminal 2 is needed for this preview.

## Test distance, side views, legs and mission logic

Start Terminal 1 with `preview_person:=false` (the default). Run the Terminal 2 harness from [MOBILENET_SIM.md](MOBILENET_SIM.md), **omitting `--pedestrian-sdf`** to use this 3D model. An explicit `--pedestrian-sdf .../captain/model.sdf` still selects the older photo card.

The moving `demo_sim.launch.py` also uses this figure by default. Remove any `pedestrian_sdf:=...` override from an earlier command to select it. The optional MobileNet backend still must recognize camera pixels before a person detection is published.

To edit or regenerate the asset:

```bash
cd ~/autonomy_ws/src/zane1234
python3 autonomy_repo/tools/generate_pedestrian_model.py
```

## Recorded camera tests

Actual MobileNet, threshold strictly above 0.50, default downward camera. Repeated static frames are regression samples, not independent estimates of hardware recall.

| View | Accepted as person | Score range |
|---|---:|---:|
| person_near | 14/14 | 0.768–0.933 |
| person_mid | 16/16 | 0.729–0.825 |
| person_far | 0/14 | 0.133–0.169 |
| person_slanted | 14/14 | 0.680–0.755 |
| person_oblique | 0/11 | 0.395–0.488 |
| person_legs | 0/12 | 0.088–0.107 |
| person_partial | 17/17 | 0.557–0.943 |

Every passing person-view case also caused the actual mission manager to enter `pedestrian`. Far, oblique and legs-only views still fail; this model does not solve those detector limitations. The first run hit a ROS context error during the partial-view test. The partial-view and final empty-scene cases completed successfully after restarting the test simulation. The two runs and interruption are preserved in the report.

[Rendered views](docs/pedestrian_3d_views.jpg) · [Full measurements](docs/pedestrian_3d_results.json) · [Level-camera preview](docs/pedestrian_3d_preview.jpg).
