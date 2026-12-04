# Detailed partial-view test — 2026-12-04

**These tests do not support relying on leg-only recognition of the toy.**
Full-body controls work well, but many partial views never reach the current
`person` score cutoff of 0.50. This is a follow-up to the earlier, easier
[87-case test](CAPTAIN_AMERICA_STRESS_TEST.md); three successful large leg crops
in that test did not establish robust partial-view recognition.

## Inputs and model

We used the same three public shieldless Captain America reference photos,
not the chat attachment or the actual demo toy. Their source pages, image URLs,
and manually inspected figure boxes are in
[the source manifest](docs/captain_america_test_sources.json).

Inference used the repository driver's SSDLite320 MobileNetV3 Large COCO_V1
checkpoint with PyTorch 2.5.1 / torchvision 0.20.1 on the local CPU. No training,
threshold changes, or mission behavior changes were made.

The main suite has 123 cases: each figure gets a full-body control, six body
regions at three scales with two hiding methods, two combined-distortion
lower-leg cases, and two negative controls. The regions are below-waist,
lower legs, feet, one-sided lower body, torso, and left half of the body.

Visual inspection showed that the below-waist region (bottom 45% of the figure
box) could retain glove tips near the thighs. A supplementary **36-case strict
suite** starts at 63% of the full figure height, below the gloves in all three
photos, and tests both legs and one leg at three scales with both hiding
methods. The lower-leg region (bottom 27%) and feet region (bottom 10%) also
exclude the hands and upper body. Total: **159 additional cases**.

Each source photo is fitted into a 640×480 canvas without stretching. Cropped
views remove hidden portions completely and position the remaining strip at a
frame boundary; covered views mask hidden body portions with gray rectangles
while retaining scene context. Scales are 1, 0.5 and 0.25. Combined lower-leg
cases add scale 0.5, image-plane tilt 15 degrees, projective warp 0.15,
brightness ×0.5 and Gaussian blur radius 1.5 pixels.

## Results at score > 0.50

The hardware publishes `person` whenever **any** returned person score exceeds
0.50. That is the criterion used below. An additional diagnostic checks overlap
with the visible body box, but the real driver does not apply that overlap rule.
No pass/fail classifications in this run differed between the two criteria.

| Group | Person reports / cases |
|---|---:|
| Full-body controls | 3 / 3 |
| Strict both legs, no hands or upper body | **2 / 18** |
| Strict one leg, no hands or upper body | **3 / 18** |
| Lower legs, including combined distortions | **1 / 24** |
| Feet only | **0 / 18** |
| Torso fragment | 4 / 18 |
| Left half of body | 7 / 18 |
| Negative controls | 0 / 6 |

These groups cover the most relevant cases; the remaining 36 main-suite
below-waist and one-sided lower-body cases are recorded in the JSON and gallery.
The counts are correlated synthetic cases, **not a real-world accuracy or
recall estimate**.

Examples, in source order (marble background, table, figure-only listing):

| View | Marble | Table | Figure-only |
|---|---:|---:|---:|
| Full body | 0.9974 | 0.9991 | 0.9982 |
| Strict legs cropped, largest scale | 0.7514 | 0.1552 | 0.5085 |
| Strict legs cropped, half scale | 0.2298 | 0.3249 | 0.4463 |
| Strict legs with upper body covered, largest scale | 0.3189 | 0.1892 | 0.1008 |
| Lower legs cropped, largest scale | 0.7499 | 0.0101 | 0.0163 |
| Lower legs with upper body covered, largest scale | 0.0328 | 0.0132 | 0.0249 |

There was also one **wrong-class prediction** in an artificial covered-body
image: the marble figure's below-waist view produced `stop sign = 0.9277`,
while `person = 0.3648`. The predicted stop-sign box covers the gray occluder.
That label would enter stop-sign logic under the current driver settings,
rather than pedestrian-wait logic. This is a synthetic occluder artifact, not
evidence that the unmodified real toy is classified as a stop sign.
No `teddy bear` score exceeded 0.50. Median local inference was 1.197 seconds;
this is not a measurement of the TurtleBot's processor.

[Selected images](docs/captain_america_partial_examples.jpg) ·
[Wrong-class example](docs/captain_america_partial_false_stop.jpg) ·
[All scores and transformation identifiers](docs/captain_america_partial_results.json)

## Inspect and reproduce

```bash
xdg-open ~/autonomy_ws/artifacts/captain-america-partial-views/index.html
xdg-open ~/autonomy_ws/artifacts/captain-america-strict-legs/index.html

cd ~/autonomy_ws/src/zane1234
TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/stress_pedestrian_toy.py \
  ~/autonomy_ws/artifacts/captain-america-stress/sources/manifest.json \
  --partial-only --output ~/autonomy_ws/artifacts/captain-america-partial-views

TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/stress_pedestrian_toy.py \
  ~/autonomy_ws/artifacts/captain-america-stress/sources/manifest.json \
  --strict-legs-only --output ~/autonomy_ws/artifacts/captain-america-strict-legs
```

Each gallery links to the exact input image; full predictions are in its
`report.json`. On another machine, download source photos from the source
manifest and place them beside that manifest. The temporary Python environment
and weight cache may disappear after reboot.

## Limits and implication for the mission

These synthetic manipulations contain artificial borders and occluders; they
are not actual camera approaches, new 3D viewpoints, or real arena backgrounds.
The apparent pixel heights cannot be converted into a detection distance here.
The full-body controls also cannot validate the actual prop or camera.

The actionable finding is that a toy can remain visible while producing no
accepted `person` reports. The current rule resumes after 3 seconds without
reports, so detector silence alone does not establish that the toy has left
the crossing. A view containing more of the figure should be tested on the
actual camera, and any release rule should be validated with footage of the
toy remaining stationary while partly hidden. These tests do not alter that
rule or establish physical stopping clearance.
