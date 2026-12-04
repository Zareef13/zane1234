#!/usr/bin/env python3
"""Build an original, three-dimensional shieldless superhero toy for Gazebo.

Assumed height: 0.30 m. Front faces -X, feet rest at Z=0. All geometry is
native SDF: no photographic billboard, external downloads, or texture paths.
"""
from pathlib import Path
import math
from xml.etree import ElementTree as ET

OUTPUT = Path(__file__).resolve().parents[1] / 'worlds' / 'pedestrian' / 'model.sdf'
COLORS = {'blue': '.035 .10 .23', 'red': '.64 .025 .035',
          'white': '.88 .89 .85', 'skin': '.67 .43 .28',
          'black': '.018 .022 .025', 'belt': '.075 .085 .10', 'silver': '.42 .46 .49'}


def generate():
    sdf=ET.Element('sdf',version='1.8')
    model=ET.SubElement(sdf,'model',name='demo_pedestrian')
    ET.SubElement(model,'static').text='true'
    link=ET.SubElement(model,'link',name='figure')

    def part(name,xyz,size,color,shape='ellipsoid',rpy=(0,0,0),collision=False):
        visual=ET.SubElement(link,'visual',name=name)
        pose=' '.join(f'{v:.7f}' for v in (*xyz,*rpy))
        ET.SubElement(visual,'pose').text=pose
        geometry=ET.SubElement(visual,'geometry')
        body=ET.SubElement(geometry,shape)
        key={'ellipsoid':'radii','box':'size'}[shape]
        ET.SubElement(body,key).text=' '.join(f'{v:.7f}' for v in size)
        material=ET.SubElement(visual,'material')
        rgb=COLORS[color]
        ET.SubElement(material,'ambient').text=rgb+' 1'
        ET.SubElement(material,'diffuse').text=rgb+' 1'
        ET.SubElement(material,'specular').text='.12 .12 .12 1'
        if collision:
            # Matching box bounds are portable across Fortress physics engines.
            c=ET.SubElement(link,'collision',name=name+'_collision')
            ET.SubElement(c,'pose').text=pose
            g=ET.SubElement(c,'geometry');b=ET.SubElement(g,'box')
            dims=size if shape=='box' else tuple(2*v for v in size)
            ET.SubElement(b,'size').text=' '.join(f'{v:.7f}' for v in dims)

    part('pelvis',(0,0,.158),(.024,.036,.020),'blue',collision=True)
    part('waist',(0,0,.183),(.023,.030,.027),'white')
    part('chest',(0,0,.215),(.030,.043,.035),'blue',collision=True)
    part('neck',(0,0,.253),(.013,.015,.014),'skin')
    part('helmet',(0,0,.278),(.021,.021,.022),'blue',collision=True)
    part('jaw',(-.014,0,.265),(.013,.015,.011),'skin')
    part('nose',(-.024,0,.276),(.006,.004,.006),'skin')
    part('chin',(-.020,0,.259),(.006,.009,.004),'skin')
    part('mouth',(-.026,0,.264),(.001,.007,.001),'black')
    for side in (-1,1):
        tag='left' if side==1 else 'right'
        part(tag+'_ear',(0,side*.021,.277),(.007,.004,.009),'skin')
        part(tag+'_eye_socket',(-.020,side*.009,.281),(.003,.006,.004),'skin')
        part(tag+'_eye',(-.023,side*.009,.282),(.0015,.0035,.0017),'white')
        part(tag+'_pupil',(-.0245,side*.009,.282),(.001,.0012,.0013),'black')
        part(tag+'_shoulder',(0,side*.044,.231),(.022,.019,.021),'blue',collision=True)
        part(tag+'_upper_arm',(0,side*.055,.207),(.015,.015,.027),'blue',rpy=(side*.15,0,0),collision=True)
        part(tag+'_elbow',(-.002,side*.059,.183),(.014,.014,.014),'blue')
        part(tag+'_glove',(-.005,side*.062,.165),(.015,.015,.022),'red',collision=True)
        part(tag+'_fist',(-.009,side*.064,.145),(.014,.014,.012),'red')
        part(tag+'_thumb',(-.020,side*.057,.148),(.006,.006,.009),'red')
        part(tag+'_thigh',(0,side*.023,.132),(.020,.018,.030),'blue',collision=True)
        part(tag+'_knee',(-.002,side*.025,.103),(.017,.017,.017),'blue')
        part(tag+'_shin',(0,side*.026,.074),(.015,.016,.028),'blue',collision=True)
        part(tag+'_boot_cuff',(-.001,side*.027,.060),(.018,.019,.012),'red')
        part(tag+'_boot',(-.003,side*.027,.033),(.017,.018,.028),'red',collision=True)
        part(tag+'_foot',(-.013,side*.027,.010),(.048,.035,.020),'red',shape='box',collision=True)
        # Raised helmet A, on its front face.
        part(tag+'_helmet_A',(-.020,side*.002,.293),(.002,.0015,.009),'white',shape='box',rpy=(side*.35,0,0))
    part('helmet_A_bar',(-.021,0,.291),(.002,.006,.0015),'white',shape='box')
    part('belt',(0,0,.169),(.050,.074,.012),'belt',shape='box')
    part('buckle',(-.027,0,.169),(.006,.016,.014),'silver',shape='box')
    for i,y in enumerate((-.020,-.010,0,.010,.020)):
        part(f'abdomen_stripe_{i}',(-.023,y,.189),(.004,.009,.029), 'red' if i%2==0 else 'white',shape='box')
    # Five raised points around a small chest badge, built as 3D solids.
    part('badge_center',(-.030,0,.225),(.002,.007,.007),'white')
    for i in range(5):
        angle=2*math.pi*i/5
        part(f'badge_point_{i}',(-.030,.006*math.sin(angle),.225+.006*math.cos(angle)),
             (.002,.0025,.008),'white',rpy=(-angle,0,0))
    ET.indent(sdf)
    return ET.tostring(sdf,encoding='unicode')+'\n'


if __name__=='__main__':
    OUTPUT.parent.mkdir(parents=True,exist_ok=True)
    OUTPUT.write_text(generate())
    print(OUTPUT)
