#!/usr/bin/env python3
"""Original 3D plush approximation based on the user's front/back reference photos.

Front faces -X. Dimensions are assumed: roughly 0.38 m nose-to-tail,
0.23 m across the splayed feet and 0.32 m to the antlers. Not a toy scan.
"""
from pathlib import Path
import math
from xml.etree import ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw, ImageFilter

OUTPUT=Path(__file__).resolve().parents[1]/'worlds'/'rudolph'
COLORS={'fur':'.58 .34 .14','cream':'.88 .84 .71','red':'.67 .015 .035',
        'hoof':'.055 .035 .025','eye':'.012 .009 .006','shine':'.92 .92 .88'}


def fur_texture():
    rng=np.random.default_rng(45)
    noise=rng.normal(0,15,(512,512))
    rgb=np.clip(np.array([153,108,60])+noise[:,:,None],0,255).astype('uint8')
    im=Image.fromarray(rgb).filter(ImageFilter.GaussianBlur(.5));draw=ImageDraw.Draw(im)
    for _ in range(22000):
        x,y=rng.integers(0,512,2);v=int(rng.integers(-28,29));length=int(rng.integers(3,10))
        color=tuple(int(np.clip(c+v,0,255)) for c in (153,108,60))
        draw.line((int(x),int(y),int(x)+int(rng.integers(-3,4)),int(y)+length),fill=color,width=1)
    im.save(OUTPUT/'fur.png')


def generate():
    root=ET.Element('sdf',version='1.8');model=ET.SubElement(root,'model',name='demo_rudolph')
    ET.SubElement(model,'static').text='true';link=ET.SubElement(model,'link',name='plush')
    def part(name,xyz,size,color,rpy=(0,0,0),collision=False):
        v=ET.SubElement(link,'visual',name=name);pose=' '.join(f'{q:.7f}' for q in (*xyz,*rpy))
        ET.SubElement(v,'pose').text=pose;g=ET.SubElement(v,'geometry');e=ET.SubElement(g,'ellipsoid')
        ET.SubElement(e,'radii').text=' '.join(map(str,size));m=ET.SubElement(v,'material')
        rgb='1 1 1' if color=='fur' else COLORS[color]
        ET.SubElement(m,'ambient').text=rgb+' 1';ET.SubElement(m,'diffuse').text=rgb+' 1'
        ET.SubElement(m,'specular').text='.015 .015 .015 1'
        if color=='fur':
            pbr=ET.SubElement(m,'pbr');metal=ET.SubElement(pbr,'metal')
            ET.SubElement(metal,'albedo_map').text='model://rudolph/fur.png'
            ET.SubElement(metal,'roughness').text='1';ET.SubElement(metal,'metalness').text='0'
        if collision:
            c=ET.SubElement(link,'collision',name=name+'_collision');ET.SubElement(c,'pose').text=pose
            b=ET.SubElement(ET.SubElement(c,'geometry'),'box');ET.SubElement(b,'size').text=' '.join(str(2*q) for q in size)
    def limb(name,a,b,radii,color,collision=False):
        delta=np.subtract(b,a);length=float(np.linalg.norm(delta));center=(np.array(a)+b)/2
        yaw=math.atan2(delta[1],delta[0]);pitch=math.acos(delta[2]/length)
        part(name,center,(*radii,length/2+radii[0]*.5),color,(0,pitch,yaw),collision)
    part('long_body',(.025,0,.108),(.118,.062,.065),'fur',collision=True)
    part('white_belly',(.024,0,.060),(.098,.049,.025),'cream')
    part('chest',(-.065,0,.130),(.050,.053,.065),'fur')
    part('white_chest',(-.105,0,.125),(.011,.030,.044),'cream')
    part('head',(-.107,0,.195),(.054,.053,.060),'fur',collision=True)
    part('muzzle',(-.151,0,.176),(.029,.037,.028),'fur')
    part('white_chin',(-.153,0,.156),(.023,.030,.010),'cream')
    part('red_nose',(-.178,0,.182),(.012,.016,.011),'red')
    part('tail',(.147,0,.150),(.025,.025,.038),'fur',(0,.5,0))
    part('white_tail_tip',(.166,0,.156),(.012,.021,.026),'cream',(0,.5,0))
    # Thin red collar, bow loops and hanging ribbon ends.
    part('collar',(-.080,0,.150),(.032,.056,.008),'red',(0,-.35,0))
    part('bow_knot',(-.112,0,.140),(.010,.010,.010),'red')
    for side in (-1,1):
        tag='left' if side==1 else 'right'
        part(tag+'_bow_loop',(-.113,side*.022,.143),(.006,.025,.011),'red',(side*.35,0,0))
        part(tag+'_ribbon_end',(-.116,side*.014,.117),(.005,.010,.027),'red',(side*.25,0,0))
        part(tag+'_eye_rim',(-.146,side*.034,.209),(.008,.010,.012),'cream')
        part(tag+'_eye',(-.151,side*.035,.209),(.007,.007,.009),'eye')
        part(tag+'_eye_glint',(-.157,side*.034,.212),(.0015,.002,.0025),'shine')
        part(tag+'_ear',(-.092,side*.064,.231),(.018,.039,.014),'fur',(side*.40,0,0))
        part(tag+'_ear_inner',(-.105,side*.067,.233),(.006,.029,.009),'cream',(side*.40,0,0))
        limb(tag+'_front_leg',(-.061,side*.047,.100),(-.145,side*.080,.026),(.025,.024),'fur',True)
        part(tag+'_front_hoof',(-.156,side*.084,.018),(.027,.024,.018),'hoof',collision=True)
        limb(tag+'_hind_leg',(.108,side*.044,.099),(.133,side*.086,.024),(.028,.026),'fur',True)
        part(tag+'_hind_hoof',(.139,side*.087,.018),(.026,.025,.018),'hoof',collision=True)
        # Red fabric antlers: broad palm and three soft rounded prongs.
        part(tag+'_antler_palm',(-.103,side*.046,.263),(.010,.027,.025),'red',(side*-.35,0,0))
        limb(tag+'_antler_outer',(-.103,side*.054,.267),(-.103,side*.100,.312),(.009,.011),'red')
        limb(tag+'_antler_middle',(-.103,side*.044,.266),(-.103,side*.064,.310),(.008,.009),'red')
        limb(tag+'_antler_lower',(-.103,side*.053,.257),(-.103,side*.096,.276),(.007,.009),'red')
    ET.indent(root)
    return ET.tostring(root,encoding='unicode')+'\n'


if __name__=='__main__':
    OUTPUT.mkdir(parents=True,exist_ok=True);fur_texture()
    (OUTPUT/'model.sdf').write_text(generate());print(OUTPUT/'model.sdf')
