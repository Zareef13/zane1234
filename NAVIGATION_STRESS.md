# Navigation stress checks — 4 December 2026

The close-wall changes include a larger default map buffer, retention of the first legal step when escaping an inflated start cell, rejection of blocked snapped waypoints as tracking targets, and slow body-footprint checking when the circular lidar buffer alone rejects a lateral fence. A persistent blocked route can now attempt a short scan-checked retreat before exploration selects another goal.

## Automated checks

- **240 tests pass** across the package, including mission behavior, road/dashboard functions, planning, scan stopping arcs, and retreat cancellation.
- **108/108 deterministic planner/controller rollouts pass** across nominal corridor widths 0.40–0.70 m, straight and L-shaped corridors, three initial headings and three offsets. Smallest sampled body gap: **4.44 cm**. Longest interval without 5 cm progress: **6.9 s**.
- The earlier sweep found two genuine stalls out of 108: an angled, off-center start aimed back at its blocked snapped grid center. Preserving the initial escape step and skipping blocked targets resolved those regressions.
- A Gazebo northwest start exposed a separate lateral-buffer deadlock: over 113 seconds without 10 cm progress, despite roughly 8 cm body clearance. Its captured laser scan is now a regression fixture. The slow lateral-passage check permits movement there while still refusing an added front obstacle.

These rollouts use complete synthetic maps, ideal wall samples and kinematic motion. They exercise the actual planner, waypoint follower and scan guard, but do not model perception noise, actuator dynamics or neural detection.

## Moving Gazebo runs

The test world keeps the arena collision walls and lidar-visible geometry, removes decorative scenery, and uses a 4 ms physics step to reduce test time. These are navigation-only tests with SLAM and exploration, without traffic props, MobileNet or camera rendering. They run separately from the user's demo on ROS domain 197 and Gazebo partition `nav_stress_197`.

The measured gap is a sampled 2D chassis/wheel-to-wall distance at approximately 5 Hz, not a contact sensor. Visual fence posts protrude about 1 cm beyond their simplified collision walls. No sampled overlap does not prove the absence of contact between samples or establish hardware clearance.

The final west-start run passed: **143.58 simulated seconds, 13.924 m driven, 4.55 cm minimum sampled body-to-wall gap, zero sampled overlaps**, and exploration reported no reachable frontiers remaining. Its longest interval without 10 cm progress was 17.16 seconds; 13 rejected goals were followed by continued goal selection, with four goals reached. The completion log still reported three enclosed unknown regions (239 cells) and 1,297 other unknown cells. This is a software progress/clearance result, not proof that the entire arena was explored.

Completed numerical results are in [docs/navigation_stress_results.json](docs/navigation_stress_results.json). Full trajectories/logs remain under the workspace `artifacts/navigation-stress` and `artifacts/navigation-final` directories.

The follow-up northwest run passed its former stuck position and logged exploration completion, but its measurement recorder was interrupted. It is not counted as a quantified clearance pass. To honor the request for a quick finish, the final suite was limited to its west-start run; additional northwest and Rudolph-bend runs remain available in the command below. The retreat cancellation branches were tested in software; do not interpret normal exploration runs as physical collision-recovery trials.

A failed individual frontier plan is expected when new SLAM data invalidates a route. The requirement is that exploration selects another reachable goal and continues. A truly blocked passage must remain blocked. These bounded-duration audits do not establish that every reachable part of the arena was explored.

## Reproduce

```bash
cd ~/autonomy_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
python3 -m pytest -q src/zane1234/autonomy_repo/test
python3 src/zane1234/autonomy_repo/test/stress_navigation.py \
  --output artifacts/navigation-stress/kinematic-repeat.json
```

For three independent moving Gazebo starts (west, northwest and Rudolph bend), close other simulations first to reduce CPU contention:

```bash
bash ~/autonomy_ws/src/zane1234/autonomy_repo/tools/run_navigation_stress.sh
```

The script uses isolated user systemd units, saves one JSON/log per case, and stops its own simulator between cases and on exit. Each case is limited to 180 simulated seconds and 600 wall seconds. It does not send motion commands to the user's domain 96 simulation or to hardware. To stop only this test simulator if a previous interrupted shell left it running:

```bash
systemctl --user stop autonomy-navigation-stress.service
```

For hardware differences, timing and the exact recovery limits, see [SIM_TIMING_AND_RECOVERY.md](SIM_TIMING_AND_RECOVERY.md) and [HARDWARE_EXTRACTION.md](HARDWARE_EXTRACTION.md).
