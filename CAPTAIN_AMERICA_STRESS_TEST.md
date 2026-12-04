# Shieldless Captain America pedestrian test — 2026-12-04

**Follow-up:** the [159-case partial-view test](CAPTAIN_AMERICA_PARTIAL_VIEWS.md)
found frequent failures with strict leg-only views. The successful large leg
crops below should not be treated as proof of robust partial-view recognition.

The repository's detector can recognize these shieldless action figures as
`person`, but it misses some small or partly hidden views. It is not recognizing
the Captain America identity. No detector threshold or mission behavior was
changed during this test.

The chat attachment was visible to the assistant but unavailable as an image
file to the inference tools. These tests use **three public substitute photos**,
not the user's exact attachment or verified demo prop. All three were visually
checked to show a figure without a shield:

- [Figure on marble background](https://poshmark.com/listing/Captain-America-Titan-Hero-Avengers-Marvel-Comics-12-Action-Figure-Hasbro-2013-64a6d0ecd90959cb44d3893d)
- [Classic-suit figure on a table](https://poshmark.com/listing/Hasbro-Marvel-Titan-Hero-Series-Captain-America-12-Action-Figure-Classic-Suit-6918fafa450b42d9d14a17bf)
- [Figure-only listing, angled slightly](https://poshmark.com/listing/2013-Captain-America-Figure-Only-12-Hasbro-Titan-Hero-Series-Avengers-Marvel-6355fe747687ee4a30307095)

## Model and method

PyTorch 2.5.1 / torchvision 0.20.1, official SSDLite320 MobileNetV3 Large
COCO_V1 weights: the same checkpoint selected by the repository's driver.
Actual robot installation and runtime remain unverified.

Each of three 580×580 photos was tested in 29 cases: original; five smaller
image scales; four image-plane rotations; two projective warps; four side
occlusions; head, legs and torso covered separately; two blur strengths; two
brightness reductions; two combined distortions; upper-body-only and
legs-only crops; and two simple negative controls. Total: **87 cases**.

Acceptance required a `person` score strictly above 0.50 and overlap with the
manually inspected figure box (IoU at least 0.30). For cropped views, the box
covers the visible fragment. There were no cases where a person prediction
above 0.50 was rejected solely by the overlap check.

## Results

Scores in the table follow the source order above. Pixel heights are in the
580-pixel-high input, before the model's internal resize to 320×320.

| Test | Marble | Table | Figure-only | Accepted |
|---|---:|---:|---:|---:|
| Original, 522–549 px tall | 0.9971 | 0.9985 | 0.9973 | 3/3 |
| Half image size, 261–275 px tall | 0.9433 | 0.5403 | 0.9785 | 3/3 |
| Quarter image size, 131–137 px tall | 0.5142 | 0.4994 | 0.7600 | 2/3 |
| 15% image size, 78–82 px tall | 0.0550 | 0.0578 | 0.0738 | 0/3 |
| Image-plane rotation +30 degrees | 0.6138 | 0.9976 | 0.9925 | 3/3 |
| Projective warp parameter 0.20 | 0.9270 | 0.9946 | 0.3220 | 2/3 |
| Right 30% of figure box covered | 0.9723 | 0.9968 | 0.4457 | 2/3 |
| Head covered | 0.9880 | 0.9828 | 0.6685 | 3/3 |
| Legs-only crop | 0.7468 | 0.8758 | 0.9104 | 3/3 |
| Combined distortion at quarter size | 0.1805 | 0.6387 | 0.8203 | 2/3 |

Combined distortion uses a 15-degree image rotation, projective warp parameter
0.15, a gray block over the left 15% of the transformed box, brightness ×0.65,
and Gaussian blur radius 0.8 pixels. Some more degraded variants score higher
than less degraded ones; scores are not monotonic with size or image quality.

Of the 81 positive synthetic cases, 74 were accepted. The six simple negative
control instances produced no accepted person detections. No `stop sign` or
`teddy bear` score exceeded 0.50 in any case. These counts are **not estimates of
real-world recall or false-positive rate**: variants are highly correlated and
the negative controls are only repeated gray images and stretched background
strips. Median local inference time was 1.269 seconds, not a robot benchmark.

[Selected comparison images](docs/captain_america_stress_examples.jpg) ·
[All scores](docs/captain_america_stress_results.json) ·
[Source URLs and manually inspected boxes](docs/captain_america_test_sources.json)

## Inspect or repeat locally

```bash
xdg-open ~/autonomy_ws/artifacts/captain-america-stress/index.html

cd ~/autonomy_ws/src/zane1234
TORCH_HOME=/tmp/detector-check-weights /tmp/detector-check-env/bin/python \
  autonomy_repo/tools/stress_pedestrian_toy.py \
  ~/autonomy_ws/artifacts/captain-america-stress/sources/manifest.json \
  --output ~/autonomy_ws/artifacts/captain-america-stress
```

The gallery links to the exact unannotated test inputs. Full prediction logs
and annotated outputs are alongside it. The local source images and manifest
are in its `sources` directory; they are not bundled with the repository. For
another machine, download the images listed in the source manifest and place
that manifest beside them. The temporary Python environment/weight cache may
disappear after reboot.

## Implications for the demo

The `person` label is a plausible starting point for this toy. A single
accepted report already pauses the current mission logic. However, small or
occluded views can drop below the cutoff while the toy is still present.
The existing release rule (3 seconds without accepted person reports) is not
proof that the crossing is physically clear. This test does not change that rule.

These are synthetic 2D changes to mostly frontal product photos. Gray image
borders, block occlusions and cropped body parts introduce artificial context.
They do not reproduce camera motion, real side/back views, arena clutter,
calibrated distance, or temporal detection continuity. The toy in the attachment
also has a different background. Actual-prop images from the USB camera at
robot height, including a stationary toy that must keep the robot waiting,
remain necessary before claiming hardware reliability.
