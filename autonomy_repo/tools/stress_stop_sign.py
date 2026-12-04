#!/usr/bin/env python3
"""Deterministic image perturbations for the driver's SSDLite COCO model.

Synthetic stress cases are not independent real-world validation samples.
Scale is apparent pixel size, not calibrated distance. Perspective is a 2D
warp, not a rendered 3D camera viewpoint. No ROS or motion is involved.
"""
import argparse
import html
import json
from pathlib import Path
import time

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter, ImageOps
import torch
import torchvision
from torchvision.models.detection import (
    SSDLite320_MobileNet_V3_Large_Weights, ssdlite320_mobilenet_v3_large,
)
from torchvision.transforms.functional import to_tensor


def cleaned_sample(path):
    img = cv2.imread(str(path))
    mask = np.zeros(img.shape[:2], dtype=np.uint8)
    # Remove the fixture's baked-in green text and rectangle, preserving the sign.
    cv2.rectangle(mask, (12, 8), (101, 44), 255, -1)
    cv2.rectangle(mask, (390, 98), (566, 139), 255, -1)
    cv2.rectangle(mask, (399, 129), (541, 272), 255, 13)
    return Image.fromarray(cv2.cvtColor(
        cv2.inpaint(img, mask, 5, cv2.INPAINT_TELEA), cv2.COLOR_BGR2RGB))


def warp(image, box, scale=1., tilt=0., perspective=0.):
    w, h = image.size
    src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
    # Compress the right side vertically to produce a reproducible projective view.
    dst = np.float32([[0, 0], [w * (1 - perspective), h * perspective / 2],
                      [w * (1 - perspective), h * (1 - perspective / 2)], [0, h]])
    project = cv2.getPerspectiveTransform(src, dst)
    affine = np.eye(3)
    affine[:2] = cv2.getRotationMatrix2D((w / 2, h / 2), tilt, scale)
    matrix = affine @ project
    pixels = cv2.warpPerspective(np.array(image), matrix, (w, h),
                                borderValue=(110, 110, 110))
    x1, y1, x2, y2 = box
    corners = np.float32([[[x1, y1], [x2, y1], [x2, y2], [x1, y2]]])
    points = cv2.perspectiveTransform(corners, matrix)[0]
    target = [float(points[:, 0].min()), float(points[:, 1].min()),
              float(points[:, 0].max()), float(points[:, 1].max())]
    return Image.fromarray(pixels), target


def variants(image, box):
    yield 'baseline', image.copy(), box, True
    for scale in (.75, .5, .35, .25, .15):
        pic, bounds = warp(image, box, scale=scale)
        yield f'scale_{scale:g}', pic, bounds, True
    for angle in (-30, -15, 15, 30):
        pic, bounds = warp(image, box, tilt=angle)
        yield f'tilt_{angle:+d}', pic, bounds, True
    for amount in (.15, .30, .45):
        pic, bounds = warp(image, box, perspective=amount)
        yield f'perspective_{amount:g}', pic, bounds, True
    for side in ('left', 'right'):
        for amount in (.10, .25, .40):
            pic = image.copy()
            x1, y1, x2, y2 = box
            width = (x2 - x1) * amount
            cover = (x1, y1, x1 + width, y2) if side == 'left' else (x2 - width, y1, x2, y2)
            ImageDraw.Draw(pic).rectangle(cover, fill=(80, 80, 80))
            yield f'occlude_{side}_{amount:g}', pic, box, True
    for radius in (.8, 1.5, 2.5):
        yield f'blur_{radius:g}', image.filter(ImageFilter.GaussianBlur(radius)), box, True
    for brightness in (.5, .25):
        yield f'brightness_{brightness:g}', ImageEnhance.Brightness(image).enhance(brightness), box, True
    for scale in (.75, .5):
        pic, bounds = warp(image, box, scale=scale, tilt=15, perspective=.15)
        x1, y1, x2, y2 = bounds
        ImageDraw.Draw(pic).rectangle((x1, y1, x1 + .15 * (x2-x1), y2), fill=(80, 80, 80))
        pic = ImageEnhance.Brightness(pic).enhance(.65).filter(ImageFilter.GaussianBlur(.8))
        yield f'combined_scale_{scale:g}', pic, bounds, True
    # Synthetic negative controls: sign face removed; post and scene remain.
    pixels = np.array(image)
    mask = np.zeros(pixels.shape[:2], dtype=np.uint8)
    x1, y1, x2, y2 = map(int, box)
    cv2.rectangle(mask, (x1-4, y1-4), (x2+4, y2+4), 255, -1)
    no_sign = Image.fromarray(cv2.inpaint(pixels, mask, 5, cv2.INPAINT_TELEA))
    yield 'negative_removed_sign', no_sign, None, False
    yield 'negative_gray', Image.new('RGB', image.size, (110, 110, 110)), None, False


def iou(a, b):
    intersection = max(0, min(a[2], b[2])-max(a[0], b[0])) * max(0, min(a[3], b[3])-max(a[1], b[1]))
    return intersection / max(1e-9, (a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - intersection)


def context_scales(image, box):
    """Resize only the sign face; surrounding scene and post stay fixed.

    This is another pixel-size control, not a physically correct approach view.
    Inpainting the original face introduces its own synthetic artifacts.
    """
    x1, y1, x2, y2 = map(int, box)
    face = image.crop((x1, y1, x2, y2)).convert('RGBA')
    w, h = face.size
    alpha = Image.new('L', face.size, 0)
    ImageDraw.Draw(alpha).polygon([(w*.25, 0), (w*.75, 0), (w-1, h*.25),
        (w-1, h*.75), (w*.75, h-1), (w*.25, h-1), (0, h*.75), (0, h*.25)], fill=255)
    face.putalpha(alpha)
    mask = np.zeros((image.height, image.width), np.uint8)
    mask[y1:y2, x1:x2] = np.array(alpha)
    mask = cv2.dilate(mask, np.ones((7, 7), np.uint8))
    background = Image.fromarray(cv2.inpaint(np.array(image), mask, 5, cv2.INPAINT_TELEA))
    for scale in (.75, .5, .35, .25):
        small = face.resize((round(w*scale), round(h*scale)), Image.Resampling.LANCZOS)
        x, y = round((x1+x2-small.width)/2), y2-small.height
        pic = background.copy()
        pic.paste(small, (x, y), small)
        yield f'face_only_scale_{scale:g}', pic, [x, y, x+small.width, y+small.height], True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--context-only', action='store_true', help='Run only additional sign-face size controls')
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    out = args.output
    (out / 'inputs').mkdir(parents=True, exist_ok=True)
    (out / 'annotated').mkdir(exist_ok=True)
    torch.set_num_threads(max(1, args.threads))
    weights = SSDLite320_MobileNet_V3_Large_Weights.COCO_V1
    model = ssdlite320_mobilenet_v3_large(weights=weights).eval()
    sources = [
        ('sample_cleaned', cleaned_sample(repo/'autonomy_repo/test/frames/stop_sign.jpg'), [411, 144, 531, 260]),
        ('gazebo_camera', Image.open(repo/'docs/stop_sign_camera.png').convert('RGB'), [287, 8, 353, 79]),
    ]
    generator = context_scales if args.context_only else variants
    cases = [(source, *case) for source, image, box in sources for case in generator(image, box)]
    if not args.context_only:
        cases.append(('sample_original', 'annotated_control', Image.open(
            repo/'autonomy_repo/test/frames/stop_sign.jpg').convert('RGB'), [411, 144, 531, 260], True))
    # Real arena image is a separate context check, not pooled with synthetic cases.
    arena = repo.parent/'context/New Folder With Items/IMG_2637.jpeg'
    if arena.exists() and not args.context_only:
        cases.append(('arena_photo', 'unmodified_context', ImageOps.exif_transpose(Image.open(arena)).convert('RGB'), None, True))
    report = {'torch': torch.__version__, 'torchvision': torchvision.__version__,
              'weights': weights.url, 'threshold': .5, 'matching_iou': .3,
              'limits': 'Synthetic perturbations of two images; not real-world recall, metric distance, or physical viewpoint calibration. Cleaned sample uses inpainting. Occlusion fraction is bounding-box width. Gray warp borders are artificial. Face-only controls inpaint the original sign face and resize it while retaining the post and scene.',
              'cases': []}
    tiles = []
    with torch.inference_mode():
        model([torch.zeros(3, 480, 640)])
        for source, name, pic, box, positive in cases:
            stem = source+'-'+name
            pic.save(out/'inputs'/f'{stem}.png')
            started = time.perf_counter()
            result = model([to_tensor(pic)])[0]
            elapsed = time.perf_counter()-started
            detections = [{'class': weights.meta['categories'][int(label)],
                           'score': float(score), 'box': bbox.tolist()}
                          for label, score, bbox in zip(result['labels'], result['scores'], result['boxes'])]
            stop = [d for d in detections if d['class'] == 'stop sign']
            matched = [d for d in stop if box is None or iou(d['box'], box) >= .3]
            score = max((d['score'] for d in matched), default=0.)
            any_score = max((d['score'] for d in stop), default=0.)
            accepted = score > .5
            row = {'source': source, 'variant': name, 'positive': positive,
                   'expected_box': box, 'sign_width_pixels': None if box is None else round(box[2]-box[0], 1),
                   'score': score, 'any_stop_score': any_score, 'accepted': accepted,
                   'threshold_sweep': {str(t): score > t for t in (.3, .5, .7)},
                   'seconds': round(elapsed, 3), 'detections': detections[:10]}
            report['cases'].append(row)
            # Save progress so an interrupted benchmark retains completed cases.
            (out/'report.json').write_text(json.dumps(report, indent=2)+'\n')
            annotated = pic.copy()
            draw = ImageDraw.Draw(annotated)
            for d in stop:
                if d['score'] >= .05:
                    draw.rectangle(d['box'], outline='lime' if d['score'] > .5 else 'orange', width=2)
            annotated.thumbnail((1024, 768))
            annotated.save(out/'annotated'/f'{stem}.jpg')
            tile = Image.new('RGB', (320, 280), 'white')
            thumb = pic.copy(); thumb.thumbnail((320, 220))
            tile.paste(thumb, ((320-thumb.width)//2, 0))
            draw = ImageDraw.Draw(tile)
            draw.text((6, 222), source+' / '+name, fill='black')
            status = ('DETECTED' if accepted else 'MISSED') if positive else ('FALSE POSITIVE' if any_score > .5 else 'NEGATIVE OK')
            draw.text((6, 240), f'{status}: {score:.3f}', fill='green' if (accepted == positive) else 'red')
            draw.text((6, 258), f"sign width: {row['sign_width_pixels']} px", fill='black')
            tiles.append(tile)
            print(f'{stem}: score={score:.4f} {status} ({elapsed:.2f}s)', flush=True)
    sheet = Image.new('RGB', (320*4, 280*((len(tiles)+3)//4)), '#dddddd')
    for index, tile in enumerate(tiles):
        sheet.paste(tile, ((index % 4)*320, (index//4)*280))
    sheet.save(out/'contact-sheet.jpg', quality=90)
    cards = []
    for r in report['cases']:
        stem = r['source']+'-'+r['variant']
        cards.append(f'<article><a href="inputs/{stem}.png"><img src="annotated/{stem}.jpg"></a>'
                     f'<p>{html.escape(stem)}<br>score: {r["score"]:.4f} · accepted: {r["accepted"]}'
                     f'<br>sign width: {r["sign_width_pixels"]} px</p></article>')
    (out/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Stop sign stress test</title>'
        '<style>body{font:16px sans-serif;margin:24px;background:#eee}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:16px}article{background:white;padding:10px}img{width:100%}</style>'
        '<h1>Stop sign image stress test</h1><p>'+html.escape(report['limits'])+'</p>'
        '<p>Acceptance: score &gt; 0.50 and overlap with the expected sign box (IoU ≥ 0.30). '
        'No matching candidate is recorded as score 0. Click an image to open the unannotated test input.</p><main>'+''.join(cards)+'</main>')
    print(f'Saved {out}/index.html', flush=True)


if __name__ == '__main__':
    main()
