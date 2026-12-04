# Stop-sign image stress test — 2026-12-04

The current detector is not consistently reliable across these synthetic
small-sign and combined-distortion cases at the configured score cutoff of 0.50.
This tests recognition; it does not test braking, physical detection distance,
or the mission manager. No operational thresholds were changed for this test.

We ran 66 cases using PyTorch 2.5.1 / torchvision 0.20.1 and the official
SSDLite320 MobileNetV3 Large COCO_V1 weights selected by the repository's hardware
driver. Actual robot software versions and throughput remain unverified.

The main suite contains 26 positive variants and 2 synthetic negative controls
for each of two source images, plus the original annotated fixture and the
unmodified real arena photo. Eight additional controls resize only the sign face
while retaining the surrounding scene and post.

## Selected results

Acceptance requires a score strictly above 0.50. Where a target box is known,
the prediction must overlap it with IoU at least 0.30. The unmodified arena
photo is checked for any stop-sign prediction, without a hand-labeled box.

| Input | Stop-sign score | Accepted? |
|---|---:|---|
| Cleaned sample, original 120-pixel sign width | 0.9991 | Yes |
| Sample face resized to 90 pixels; surroundings retained | 0.9303 | Yes |
| Sample face resized to 60 pixels; surroundings retained | 0.3412 | No |
| Sample face resized to 42 pixels; surroundings retained | 0.0494 | No |
| Sample face resized to 30 pixels; surroundings retained | No returned match | No |
| Entire sample shrunk to half size, 60-pixel sign width | 0.1332 | No |
| Sample rotated +30 degrees in the image plane | 0.9942 | Yes |
| Sample with moderate projective warp (parameter 0.30) | 0.6113 | Yes |
| Sample with stronger projective warp (parameter 0.45) | 0.0952 | No |
| Sample with left 25% of sign bounding-box width covered | 0.9747 | Yes |
| Sample with left 40% of sign bounding-box width covered | 0.9235 | Yes |
| Combined distortion, 75% image scale | 0.5117 | Barely |
| Combined distortion, 50% image scale | 0.0108 | No |
| Original clean Gazebo camera view | 0.3402 | No |
| Gazebo view with left 10% of sign box covered | 0.5071 | Barely |
| Unmodified real arena photo IMG_2637, EXIF applied | No returned candidate | No |

Combined distortion uses a 15-degree image rotation, a 0.15 projective warp,
15% left-side box occlusion, brightness multiplied by 0.65, and Gaussian blur
radius 0.8 pixels. Individual blur and dimming cases were also tested.
The increase in score after slight Gazebo occlusion illustrates that confidence
is not monotonic with visibility or a calibrated measure of scene quality.

All four synthetic negative-control instances produced no accepted stop sign.
They consist of two sign-removed scenes and repeated gray images, so they are
far too limited to estimate false-positive performance in the arena.

[Selected examples](docs/stop_sign_stress_examples.jpg) ·
[All scores and transformation identifiers](docs/stop_sign_stress_results.json)

## How to inspect and repeat

On this workspace, all generated inputs, annotated outputs and full JSON reports
are under `~/autonomy_ws/artifacts/stop-sign-stress` and
`~/autonomy_ws/artifacts/stop-sign-stress-context`. Open each `index.html` in a
browser. Clicking an image opens the exact input sent to the model.

```bash
cd ~/autonomy_ws/src/zane1234
TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/stress_stop_sign.py \
  --output ~/autonomy_ws/artifacts/stop-sign-stress

TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/stress_stop_sign.py --context-only \
  --output ~/autonomy_ws/artifacts/stop-sign-stress-context

xdg-open ~/autonomy_ws/artifacts/stop-sign-stress/index.html
xdg-open ~/autonomy_ws/artifacts/stop-sign-stress-context/index.html
```

The temporary Python environment and weight cache may disappear after reboot.
The optional arena-photo case is included only if the context photo exists at
the expected workspace path. Its absence yields 57 main-suite cases, not 58.

## Limits and implications

- The easy sample is an illustrative image. Its existing detection text and
  green rectangle were inpainted before generating variants. This produces
  artifacts; it does not turn the image into a real camera photograph.
- Whole-image scaling and warping add artificial gray borders. Face-only size
  controls preserve the scene but inpaint and resize the sign face; they retain
  the original post. Both protocols show failures at smaller apparent sizes.
- Pixel widths refer to the 640-pixel-wide input, before the model's internal
  320-pixel resize. They are not known distances. No metric detection range or
  equivalent physical viewing angle is inferred from these transformations.
- Occlusion percentages describe bounding-box width covered by a gray block,
  not exact sign surface area or realistic foliage/person occlusion.
- These are correlated variants of two sources, not a representative test set.
  Do not report their acceptance fraction as real-world accuracy or recall.
- Real-prop camera footage is still needed to assess viewing angles, exposure,
  motion blur and backgrounds. Lowering the score cutoff alone does not fix
  the much lower scores in several smaller and combined cases.
- Removing the three-report stop rule fixes a timing barrier after recognition.
  It cannot make the detector recognize a sign that is below its score cutoff.
