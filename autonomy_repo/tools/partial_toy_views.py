"""Deterministic partial-view inputs; no inference or ROS side effects."""
from PIL import Image, ImageDraw, ImageEnhance, ImageFilter
from stress_stop_sign import warp


def partial_views(image, box, strict=False):
    # Place the square reference photo into a camera-shaped frame without stretching.
    factor = min(640 / image.width, 480 / image.height)
    photo = image.resize((round(image.width*factor), round(image.height*factor)), Image.Resampling.LANCZOS)
    ox, oy = (640-photo.width)//2, (480-photo.height)//2
    base = Image.new('RGB', (640,480), (110,110,110))
    base.paste(photo,(ox,oy))
    x1,y1,x2,y2 = [box[0]*factor+ox,box[1]*factor+oy,box[2]*factor+ox,box[3]*factor+oy]
    full_box = [x1,y1,x2,y2]
    if not strict:
        yield 'full_body_control',base.copy(),full_box,True
    # Fractions of the manually inspected full figure bounding box.
    regions = {'legs':(0,.55,1,1), 'lower_legs':(0,.73,1,1),
               'feet':(0,.90,1,1), 'one_leg':(0,.55,.5,1),
               'torso':(0,.20,1,.55), 'left_half':(0,0,.5,1)}
    if strict:
        # The higher bottom-45% crops can retain glove tips beside the thighs.
        # Start below all visible gloves in these three inspected source photos.
        regions = {'strict_legs':(0,.63,1,1),'strict_one_leg':(0,.63,.5,1)}
    for name,(left,top,right,bottom) in regions.items():
        a,b,c,d = (round(x1+left*(x2-x1)),round(y1+top*(y2-y1)),
                   round(x1+right*(x2-x1)),round(y1+bottom*(y2-y1)))
        for mode in ('crop','covered'):
            if mode=='covered':
                pic=base.copy(); draw=ImageDraw.Draw(pic)
                # Cover hidden body portions plus a small margin; do not erase
                # unrelated scene context. The retained strip is the only body evidence.
                margin=5
                if top>0:draw.rectangle((x1-margin,y1-margin,x2+margin,b-1),fill=(80,80,80))
                if bottom<1:draw.rectangle((x1-margin,d+1,x2+margin,y2+margin),fill=(80,80,80))
                if left>0:draw.rectangle((x1-margin,b,a-1,d),fill=(80,80,80))
                if right<1:draw.rectangle((c+1,b,x2+margin,d),fill=(80,80,80))
                bounds=[a,b,c,d]
            else:
                # Remove hidden parts from the image entirely, retaining surrounding
                # background where possible. Top-cropped legs meet the frame's top edge.
                crop_box=[0 if left==0 else a,0 if top==0 else b,
                          640 if right==1 else c,480 if bottom==1 else d]
                crop=base.crop(crop_box)
                px=640-crop.width if right<1 else 0
                py=0 if top>0 else 480-crop.height
                pic=Image.new('RGB',base.size,(110,110,110));pic.paste(crop,(px,py))
                bounds=[a-crop_box[0]+px,b-crop_box[1]+py,c-crop_box[0]+px,d-crop_box[1]+py]
            for scale in (1.,.5,.25):
                changed,changed_box=warp(pic,bounds,scale=scale)
                yield f'{name}_{mode}_scale_{scale:g}',changed,changed_box,True
            if name=='lower_legs':
                changed,changed_box=warp(pic,bounds,scale=.5,tilt=15,perspective=.15)
                changed=ImageEnhance.Brightness(changed).enhance(.5).filter(ImageFilter.GaussianBlur(1.5))
                yield f'{name}_{mode}_combined',changed,changed_box,True
    if strict:
        return
    yield 'negative_gray',Image.new('RGB',base.size,(110,110,110)),None,False
    # Full removal of the toy and its immediate surrounding box.
    negative=base.copy()
    ImageDraw.Draw(negative).rectangle((x1-8,y1-8,x2+8,y2+8),fill=(80,80,80))
    yield 'negative_toy_covered',negative,None,False
