# Three-dimensional pedestrian toy

An original procedural humanoid with a blue suit, red boots/gloves, a helmet and face, separate arms and legs, and a raised white chest badge. There is no shield and no photograph or billboard. Native SDF geometry makes it viewable from the front, side, and back without texture downloads.

- Assumed height: **0.30 m**; maximum width about **0.156 m**.
- Front: **-X**; feet rest at **Z=0**. A yaw of 0 faces a robot looking +X.
- Static prop, with collision boxes around the main body parts and feet. Lidar can see it. It is not a walking actor; the existing traffic scene creates/removes it at crossings.
- This is an approximation of the shieldless superhero toy, not a measured replica of the physical Captain America figure. MobileNet recognition must be evaluated separately.
- Rebuild with `python3 autonomy_repo/tools/generate_pedestrian_model.py` from the repository root.

This is the default `person` model in `sim_detector.py` and the default input for `test/check_gazebo_mobilenet.py`. `pedestrian_sdf:=...` and `--pedestrian-sdf ...` still allow other models or the earlier photo-card test.

For a stationary preview, use `mobilenet_sim_test.launch.py preview_person:=true`. For automated tests leave `preview_person:=false`; the harness controls the props itself.
