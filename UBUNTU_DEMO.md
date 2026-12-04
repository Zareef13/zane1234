# Saving Christmas demo on Ubuntu

The simulation was rehearsed on Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress. Start with [Build and run](#build-and-run) if you already have the patched course workspace at `~/autonomy_ws`.

## Set up a new workspace

Install ROS 2 Humble for Ubuntu 22.04. The ROS desktop install includes RViz. The Humble `ros_gz` packages bring in Gazebo Fortress. [ROS 2 installation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html) · [Gazebo and ROS setup](https://gazebosim.org/docs/fortress/ros_installation/)

```bash
sudo apt update
sudo apt install git ros-dev-tools ros-humble-desktop ros-humble-ros-gz \
  python3-numpy python3-scipy python3-pytest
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

[The arena world](autonomy_repo/worlds/demo_arena.sdf) holds the physical barriers and paint. [The traffic layout](autonomy_repo/worlds/demo_arena.traffic.json) holds the west-crosswalk spawn, the photographed stop sign on the east crossing, and the timed pedestrians. Rudolph sits in the open right-central bend between the northeast planting bed and the long curved island. The facing fences and plants have been pulled back to match the open bend visible in `IMG_2637`–`IMG_2639`; its narrowest fence-to-fence gap is approximately 0.73 m in this model. This is a photo-based estimate, not a measured arena width.

From the repository root, run `python3 autonomy_repo/tools/generate_demo_arena_world.py` and then `python3 autonomy_repo/tools/generate_demo_arena_details.py` to regenerate the collision world and decorative mesh. Rebuild `autonomy_repo` to install those assets after editing them.

With the live lidar guard enabled, this course uses a tighter grid buffer through its narrow bends. The navigator still favors extra space from walls and checks its stopping arc against each scan.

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
