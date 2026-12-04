#!/usr/bin/env python3
"""Make a flat textured Gazebo stand-in from a photo, with explicit dimensions.

This is a photo card, not a reconstruction of a three-dimensional toy.
"""
import argparse
import json
from pathlib import Path
from xml.sax.saxutils import escape
from PIL import Image, ImageOps


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('image',type=Path)
    p.add_argument('--crop',nargs=4,type=int,metavar=('LEFT','TOP','RIGHT','BOTTOM'))
    p.add_argument('--height',type=float,default=.30,help='Assumed physical photo-card height, metres')
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    if not 0<args.height<2:p.error('height must be between 0 and 2 m')
    image=ImageOps.exif_transpose(Image.open(args.image)).convert('RGB')
    if args.crop:
        x1,y1,x2,y2=args.crop
        if not(0<=x1<x2<=image.width and 0<=y1<y2<=image.height):p.error('crop is outside the image')
        image=image.crop(args.crop)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    image.save(out/'texture.png')
    height=args.height;width=height*image.width/image.height
    # Front normal -X. A camera looking +X sees the photo upright.
    (out/'card.obj').write_text(f'''v 0 {width/2} 0
v 0 {-width/2} 0
v 0 {-width/2} {height}
v 0 {width/2} {height}
vt 0 0
vt 1 0
vt 1 1
vt 0 1
vn -1 0 0
f 1/1/1 2/2/1 3/3/1
f 1/1/1 3/3/1 4/4/1
''')
    mesh=escape((out/'card.obj').as_uri());texture=escape((out/'texture.png').as_uri())
    sdf=f'''<sdf version='1.8'><model name='photo_card'><static>true</static>
<link name='card'><visual name='photo'><visibility_flags>2</visibility_flags>
<geometry><mesh><uri>{mesh}</uri></mesh></geometry>
<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
<pbr><metal><albedo_map>{texture}</albedo_map><metalness>0</metalness><roughness>1</roughness></metal></pbr>
</material></visual></link></model></sdf>'''
    (out/'model.sdf').write_text(sdf)
    (out/'metadata.json').write_text(json.dumps({'source':str(args.image.resolve()),'crop':args.crop,
        'height_m':height,'width_m':width,'type':'flat photographic stand-in; not a 3D toy'},indent=2)+'\n')
    print(out/'model.sdf')


if __name__=='__main__':main()
