# Simulation timing and blocked-route recovery

## Why a 5.5-second stop can take 15 real seconds

Gazebo's real-time factor is simulated elapsed time divided by wall-clock elapsed time. A 5.5-second hold taking 15 wall seconds means approximately `5.5 / 15 = 0.367` real-time factor. The mission correctly waits on the simulation clock. With hardware launched using `use_sim_time:=false`, its 5.5-second hold uses real time, plus callback scheduling delay. Do not turn simulation time off in Gazebo nodes: that would create inconsistent TF and timer timestamps.

The complete demo runs physics, rendering, lidar, SLAM, navigation, MobileNet and road vision. `run_full_sim.sh` enables software rendering for this VM. These tasks compete for CPU; an additional isolated stress simulator adds load while tests are running. This does not mean the real robot's motors will move in slow motion.

Three different rates matter:

| Stream | Current implementation |
|---|---|
| Simulated raw camera | 640×480, requested 8 frames per simulated second. At 0.367× time this is at most about 2.9 frames per wall second before rendering/transport delays |
| Dashboard image stream | Each camera stream is throttled to at most 4 frames per wall second by default |
| MobileNet results | Limited by actual inference time. 1.88 seconds per inference implies at most about 0.53 results/second for sequential inference, before other overhead |

A USB camera can acquire images faster than the detector processes them. The assigned robot's USB camera and processor must be measured; the standard TurtleBot specification does not establish their FPS. The official Burger specification lists a maximum linear speed of 0.22 m/s, maximum angular speed 2.84 rad/s, dimensions 138×178×192 mm, and no stock camera. The course robot has custom sensors. Our path follower limits translation to 0.15 m/s and rotation to 0.4 rad/s. These commanded speeds remain conservative on hardware; do not raise them to compensate for a slow simulator.

Source: [ROBOTIS TurtleBot3 specifications](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/).

To reduce load while keeping MobileNet, the camera and dashboard, stop the existing full launch with Ctrl+C and restart with RViz disabled:

```bash
bash ~/autonomy_ws/src/zane1234/autonomy_repo/tools/run_full_sim.sh rviz:=false
```

Close duplicate simulations. Do not launch a second full demo alongside the first. Hardware camera acquisition and detector throughput are separate checks:

```bash
# In a terminal sourced/configured for the assigned robot, not the isolated sim domain:
timeout 12 ros2 topic hz /image
timeout 12 ros2 topic hz /detector_image
```

The second topic requires detector highlights to be enabled. `/detector_class` is event-driven and is not a reliable inference FPS measurement when nothing is recognized. The dashboard's displayed FPS is also not the raw camera's advertised capability.

## Simple recovery, without forcing through a blockage

With `lidar_guard:=true` (enabled in the full simulator and hardware extraction command):

1. The existing guard checks the requested stopping arc against lidar.
2. A lateral fence that only violates the circular buffer can be passed at at most 0.05 m/s if the swept chassis/wheels retain 4 cm clearance, or preserve an already smaller initial gap. Front obstacles still block forward travel.
3. If the commanded forward motion/turn remains blocked for 2.5 seconds, stop first and attempt one straight retreat at 0.04 m/s.
4. Retreat stops after 1.5 seconds or 6 cm measured displacement, whichever comes first. Actual braking distance is additional. Every control tick rechecks the reverse stopping arc.
5. Missing/stale lidar, inadequate full-scan coverage, a blocked rear path, a mission pause or mission completion cancels retreat. It never deliberately reverses through an occupied rear path.
6. Stop and report the blocked goal to exploration so it can choose another route. Another retreat is not permitted for 30 seconds, preventing a repeated reverse loop.

This is **blocked-route recovery**, not a physical bumper/contact detector. It cannot guarantee recovery from wheel entanglement, an object outside the lidar plane, or a collision the lidar does not observe. The footprint represents the simulated chassis and wheels; check the actual robot's attachments and sensor mounting before relying on these margins. A genuinely impassable corridor should stop the robot, rather than disable clearance checks to force movement.

See [HARDWARE_EXTRACTION.md](HARDWARE_EXTRACTION.md) for deployment checks and [NAVIGATION_STRESS.md](NAVIGATION_STRESS.md) for test scope/results.
