#!/usr/bin/env python3
"""Run the driver's SSDLite/COCO weights on images, without ROS or motion.

A single image tests recognition only. It does not establish confirmation
latency, stopping distance, or performance on a different camera / prop.
"""
import argparse
import json
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('images', nargs='+', type=Path)
    parser.add_argument('--output', type=Path, default=Path('/tmp/object-image-check'))
    parser.add_argument('--threshold', type=float, default=.5)
    parser.add_argument('--threads', type=int, default=2)
    args = parser.parse_args()
    if not 0 <= args.threshold <= 1:
        parser.error('threshold must be between 0 and 1')
    import torch
    import torchvision
    from PIL import Image, ImageDraw, ImageOps
    from torchvision.transforms.functional import to_tensor
    from torchvision.models.detection import ssdlite320_mobilenet_v3_large, SSDLite320_MobileNet_V3_Large_Weights
    torch.set_num_threads(max(1, args.threads))
    weights = SSDLite320_MobileNet_V3_Large_Weights.COCO_V1
    # This is the checkpoint selected by pretrained=True in the robot driver.
    model = ssdlite320_mobilenet_v3_large(weights=weights).eval()
    names = weights.meta['categories']
    targets = ['stop sign', 'person', 'teddy bear']
    args.output.mkdir(parents=True, exist_ok=True)
    report = {'torch': torch.__version__, 'torchvision': torchvision.__version__,
              'weights': weights.url, 'threshold': args.threshold,
              'limits': 'Image recognition only; no distance calibration or real-time mission validation.',
              'images': []}
    # Keep model initialization out of per-image latency.
    with torch.inference_mode():
        model([torch.zeros(3, 480, 640)])
        for index, path in enumerate(args.images):
            picture = ImageOps.exif_transpose(Image.open(path)).convert('RGB')
            started = time.perf_counter()
            result = model([to_tensor(picture)])[0]
            seconds = time.perf_counter()-started
            detections = [{'class': names[int(label)], 'score': round(float(score), 5),
                           'box': [round(float(x), 1) for x in box]}
                          for label, score, box in zip(result['labels'], result['scores'], result['boxes'])]
            scores = {name: max((d['score'] for d in detections if d['class'] == name), default=0.)
                      for name in targets}
            row = {'file': str(path.resolve()), 'size': list(picture.size), 'inference_seconds': round(seconds, 3),
                   'target_scores': scores,
                   'accepted_targets': [name for name in targets if scores[name] > args.threshold],
                   'sensitivity': {str(t): [name for name in targets if scores[name] > t] for t in (.3,.5,.7)},
                   'detections': detections[:30]}
            report['images'].append(row)
            # All target scores >= .05 are shown, including those rejected by the threshold.
            draw = ImageDraw.Draw(picture)
            for d in detections:
                if d['class'] in targets and d['score'] >= .05:
                    color = 'lime' if d['score'] > args.threshold else 'orange'
                    draw.rectangle(d['box'], outline=color, width=max(2, picture.width//400))
                    draw.text((d['box'][0], d['box'][1]), f"{d['class']} {d['score']:.3f}", fill=color)
            picture.thumbnail((1280,1280))
            picture.save(args.output/f'{index:02d}-{path.stem}-detections.jpg')
            print(f'{path.name}: {scores}; accepted={row["accepted_targets"]}; {seconds:.3f} s', flush=True)
    (args.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(f'Saved {args.output}/report.json', flush=True)


if __name__ == '__main__':
    main()
