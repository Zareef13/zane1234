#!/usr/bin/env python3
"""Test shieldless action-figure photos against the driver's COCO person class.

The input manifest lists local images, manually inspected figure boxes, and
source URLs. Synthetic transforms do not establish metric distance, real
viewpoint changes, or actual-prop detection reliability.
"""
import argparse
import html
import json
from pathlib import Path
import time

import numpy as np
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter, ImageOps
import torch
import torchvision
from torchvision.models.detection import (
    SSDLite320_MobileNet_V3_Large_Weights, ssdlite320_mobilenet_v3_large,
)
from torchvision.transforms.functional import to_tensor
from stress_stop_sign import iou, warp


def variants(image, box):
    yield 'baseline', image.copy(), box, True
    for scale in (.75, .5, .35, .25, .15):
        pic, bounds = warp(image, box, scale=scale)
        yield f'scale_{scale:g}', pic, bounds, True
    for angle in (-30, -15, 15, 30):
        pic, bounds = warp(image, box, tilt=angle)
        yield f'tilt_{angle:+d}', pic, bounds, True
    for amount in (.2, .4):
        pic, bounds = warp(image, box, perspective=amount)
        yield f'perspective_{amount:g}', pic, bounds, True
    x1, y1, x2, y2 = box
    for side in ('left', 'right'):
        for amount in (.15, .3):
            pic = image.copy()
            width = (x2-x1)*amount
            cover = (x1,y1,x1+width,y2) if side=='left' else (x2-width,y1,x2,y2)
            ImageDraw.Draw(pic).rectangle(cover, fill=(80,80,80))
            yield f'occlude_{side}_{amount:g}', pic, box, True
    for name, low, high in [('head_covered', 0., .22), ('legs_covered', .6, 1.), ('torso_covered', .3, .6)]:
        pic = image.copy()
        ImageDraw.Draw(pic).rectangle((x1, y1+(y2-y1)*low, x2, y1+(y2-y1)*high), fill=(80,80,80))
        yield name, pic, box, True
    for radius in (1.5, 3.):
        yield f'blur_{radius:g}', image.filter(ImageFilter.GaussianBlur(radius)), box, True
    for amount in (.5, .25):
        yield f'brightness_{amount:g}', ImageEnhance.Brightness(image).enhance(amount), box, True
    for scale in (.5, .25):
        pic, bounds = warp(image, box, scale=scale, tilt=15, perspective=.15)
        a,b,c,d = bounds
        ImageDraw.Draw(pic).rectangle((a,b,a+.15*(c-a),d), fill=(80,80,80))
        pic = ImageEnhance.Brightness(pic).enhance(.65).filter(ImageFilter.GaussianBlur(.8))
        yield f'combined_scale_{scale:g}', pic, bounds, True
    # Cropped-camera views; box is the visible fragment, not an imaginary full body.
    for name, low, high in [('upper_body_only', 0., .6), ('legs_only', .55, 1.)]:
        top, bottom = int(y1+low*(y2-y1)), int(y1+high*(y2-y1))
        crop = image.crop((0,top,image.width,bottom))
        canvas = Image.new('RGB', image.size, (110,110,110))
        offset = (image.height-crop.height)//2
        canvas.paste(crop, (0,offset))
        yield name, canvas, [x1,offset,x2,offset+crop.height], True
    # Simple controls only: these cannot estimate real-arena false positives.
    yield 'negative_gray', Image.new('RGB',image.size,(110,110,110)), None, False
    background = image.crop((0,0,70,image.height)).resize(image.size)
    yield 'negative_background_strip', background, None, False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--partial-only', action='store_true', help='Detailed legs, feet, one-leg and partial-body suite')
    parser.add_argument('--strict-legs-only', action='store_true', help='Supplementary leg crops that exclude glove tips as well as the upper body')
    args = parser.parse_args()
    generate = variants
    if args.partial_only or args.strict_legs_only:
        from partial_toy_views import partial_views
        generate = lambda image,box: partial_views(image,box,strict=args.strict_legs_only)
    sources = json.loads(args.manifest.read_text())
    out = args.output
    for folder in ('inputs','annotated'):
        (out/folder).mkdir(parents=True,exist_ok=True)
    torch.set_num_threads(2)
    weights = SSDLite320_MobileNet_V3_Large_Weights.COCO_V1
    model = ssdlite320_mobilenet_v3_large(weights=weights).eval()
    report = {'torch':torch.__version__,'torchvision':torchvision.__version__,
              'weights':weights.url,'threshold':.5,'matching_iou':.3,'sources':sources,
              'suite':'strict_legs' if args.strict_legs_only else ('partial_views' if args.partial_only else 'general'),
              'limits':'Public substitute photos, not the user attachment or actual demo prop. Synthetic 2D transformations, artificial padding/occluders and simple negatives; not metric-distance or real-world recall validation. Any person score >0.50 would produce a hardware report, regardless of bounding-box overlap.',
              'cases':[]}
    tiles=[]; cards=[]
    with torch.inference_mode():
        model([torch.zeros(3,480,640)])
        for source in sources:
            image=ImageOps.exif_transpose(Image.open(args.manifest.parent/source['file'])).convert('RGB')
            for name,pic,box,positive in generate(image,source['box']):
                stem=source['name']+'-'+name
                pic.save(out/'inputs'/f'{stem}.png')
                started=time.perf_counter()
                result=model([to_tensor(pic)])[0]
                elapsed=time.perf_counter()-started
                detections=[{'class':weights.meta['categories'][int(label)],'score':float(score),'box':bounds.tolist()}
                    for label,score,bounds in zip(result['labels'],result['scores'],result['boxes'])]
                people=[d for d in detections if d['class']=='person']
                matched=[d for d in people if box is None or iou(d['box'],box)>=.3]
                score=max((d['score'] for d in matched),default=0.)
                any_score=max((d['score'] for d in people),default=0.)
                scores={label:max((d['score'] for d in detections if d['class']==label),default=0.)
                        for label in ('person','stop sign','teddy bear')}
                row={'source':source['name'],'variant':name,'positive':positive,'expected_box':box,
                     'figure_height_pixels':None if box is None else round(box[3]-box[1],1),
                     'score':score,'any_person_score':any_score,'accepted':score>.5,
                     'hardware_person_report':any_score>.5,
                     'target_scores':scores,'threshold_sweep':{str(t):score>t for t in (.3,.5,.7)},
                     'seconds':round(elapsed,3),'detections':detections[:10]}
                report['cases'].append(row)
                (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
                annotated=pic.copy();draw=ImageDraw.Draw(annotated)
                for d in detections:
                    if d['class'] in scores and d['score']>=.05:
                        color='lime' if d['score']>.5 else 'orange'
                        draw.rectangle(d['box'],outline=color,width=2)
                        draw.text((d['box'][0],d['box'][1]),f"{d['class']} {d['score']:.3f}",fill=color)
                annotated.thumbnail((1024,768));annotated.save(out/'annotated'/f'{stem}.jpg')
                status=('PERSON REPORTED' if any_score>.5 else 'MISSED') if positive else ('FALSE POSITIVE' if any_score>.5 else 'NEGATIVE OK')
                tile=Image.new('RGB',(260,330),'white');thumb=pic.copy();thumb.thumbnail((260,260))
                tile.paste(thumb,((260-thumb.width)//2,0));draw=ImageDraw.Draw(tile)
                draw.text((5,265),stem,fill='black')
                draw.text((5,284),f'{status}: person={any_score:.3f}',fill='green' if ((any_score>.5)==positive) else 'red')
                draw.text((5,303),f"figure height: {row['figure_height_pixels']} px",fill='black')
                tiles.append(tile)
                cards.append(f'<article><a href="inputs/{stem}.png"><img src="annotated/{stem}.jpg"></a><p>{html.escape(stem)}<br>{status}: person={any_score:.4f}<br>Matched score: {score:.4f}<br>Visible height: {row["figure_height_pixels"]} px</p></article>')
                print(f'{stem}: person={any_score:.4f} {status}; matched={score:.4f}',flush=True)
    sheet=Image.new('RGB',(260*4,330*((len(tiles)+3)//4)),'#ddd')
    for i,tile in enumerate(tiles):sheet.paste(tile,((i%4)*260,(i//4)*330))
    sheet.save(out/'contact-sheet.jpg',quality=90)
    links=' · '.join(f'<a href="{html.escape(s["page_url"])}">{html.escape(s["name"])}</a>' for s in sources)
    (out/'index.html').write_text('<!doctype html><meta charset="utf-8"><title>Pedestrian toy stress test</title>'
        '<style>body{font:16px sans-serif;margin:24px;background:#eee}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:16px}article{background:white;padding:10px}img{width:100%}</style>'
        '<h1>Shieldless Captain America: person detection</h1><p>'+html.escape(report['limits'])+'</p><p>Sources: '+links+'</p>'
        '<p>Hardware reports person for any score above 0.50. Matched score additionally requires overlap with the visible figure box (IoU ≥ 0.30); hardware does not impose that overlap test. Click an image for the exact unannotated input. No returned candidate is recorded as zero.</p><main>'+''.join(cards)+'</main>')
    print(f'Saved {out}/index.html',flush=True)


if __name__=='__main__':main()
