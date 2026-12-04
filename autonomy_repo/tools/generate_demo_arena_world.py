#!/usr/bin/env python3
"""Generate the photographed arena from the rectified floor trace."""

import json
import math
from pathlib import Path


WORLD = Path(__file__).resolve().parents[1] / "worlds" / "demo_arena.sdf"
# The 900 x 750 photo frame has an estimated physical span of 4.40 x 3.66 m.
FRAME_SIZE = (900, 750)
MAT_SIZE = (4.40, 3.66)

# Trace at floor level. The forecourt is bounded by the row of plants. The
# short starter divider starts near the snowman and meets the east end board.
# Corrected road envelopes: two Burger-sized lanes through every road throat.
# These are photo-based model dimensions, not surveyed arena measurements.
BARRIERS = {'perimeter': [(14, 15), (895, 15), (895, 742), (506, 742)],
 'perimeter_west': [(14, 15), (14, 733)],
 'west_planting': [(167, 139),
                   (193, 135),
                   (220, 140),
                   (241, 153),
                   (253, 176),
                   (258, 204),
                   (254, 244),
                   (239, 294),
                   (200, 350),
                   (184, 406),
                   (184, 459),
                   (170, 504),
                   (156, 530),
                   (145, 524),
                   (139, 501),
                   (139, 460),
                   (140, 420),
                   (140, 375),
                   (140, 326),
                   (141, 277),
                   (141, 232),
                   (142, 198),
                   (148, 169),
                   (156, 150),
                   (167, 139)],
 'north_planting': [(394, 161),
                    (420, 150),
                    (480, 150),
                    (553, 151),
                    (590, 166),
                    (606, 194),
                    (597, 228),
                    (574, 238),
                    (544, 257),
                    (523, 288),
                    (503, 312),
                    (478, 332),
                    (443, 328),
                    (423, 312),
                    (407, 300),
                    (397, 271),
                    (382, 232),
                    (377, 201),
                    (383, 177),
                    (394, 161)],
 'northeast_planting': [(895, 159),
                        (869, 145),
                        (839, 135),
                        (805, 135),
                        (774, 145),
                        (746, 163),
                        (727, 186),
                        (739, 210),
                        (761, 229),
                        (786, 250),
                        (808, 276),
                        (825, 301),
                        (847, 324),
                        (872, 348),
                        (885, 365),
                        (895, 382)],
 'east_planting': [(895, 606),
                   (795, 605),
                   (746, 598),
                   (716, 583),
                   (692, 559),
                   (670, 532),
                   (650, 504),
                   (635, 476),
                   (621, 450),
                   (611, 425),
                   (610, 402),
                   (620, 383),
                   (638, 372),
                   (653, 373),
                   (669, 389),
                   (690, 414),
                   (710, 438),
                   (727, 467),
                   (742, 501),
                   (763, 534),
                   (791, 555),
                   (826, 570),
                   (854, 574),
                   (895, 565)],
 'south_planting': [(14, 733),
                    (105, 722),
                    (162, 697),
                    (218, 649),
                    (279, 602),
                    (351, 569),
                    (397, 545),
                    (446, 526),
                    (485, 526),
                    (519, 544),
                    (543, 574),
                    (569, 617),
                    (602, 666),
                    (632, 713),
                    (669, 739),
                    (700, 742)]}
ROUNDABOUT_CENTER = (327, 417)
ROUNDABOUT_RADII = (19, 25)
CROSSWALKS = (
    [((x, 143), (x, 164)) for x in range(276, 373, 15)],
    [((x, 146), (x, 166)) for x in range(632, 735, 15)],
    [((776, y), (797, y)) for y in range(615, 743, 16)],
    [((76, y), (98, y)) for y in range(606, 664, 13)],
)
# Road midlines in world metres. Each side is a separate lane; the nominal
# 27 cm lane width accommodates a 17.8 cm Burger plus lateral tracking room.
LANE_WIDTH = 0.27
ROAD_CENTERLINES = {'outer_back': [(0.38, 0.9),
                (0.38, 2.85),
                (0.48, 3.2),
                (0.8, 3.28),
                (1.55, 3.28),
                (2.7, 3.28),
                (3.9, 3.28),
                (4.08, 3.3)],
 'west_inner': [(1.55, 3.28),
                (1.55, 2.65),
                (1.53, 2.26),
                (1.36, 1.98),
                (1.2, 1.7),
                (1.22, 1.39),
                (1.55, 1.18),
                (1.9, 1.31),
                (2.23, 1.48)],
 'roundabout_east': [(1.53, 2.26), (1.8, 1.99), (1.98, 1.8), (2.23, 1.48)],
 'start': [(0.25, 0.57), (0.6, 0.57), (0.9, 0.8), (1.2, 1.12), (1.55, 1.18)],
 'west_join': [(0.38, 0.9), (0.46, 0.68), (0.6, 0.57)],
 'central': [(2.23, 1.48), (2.63, 1.7), (2.78, 1.99), (3.18, 2.35), (3.25, 2.62), (3.25, 3.28)],
 'rudolph': [(3.18, 2.35), (3.55, 2.2), (3.85, 1.94), (4.05, 1.6), (4.05, 1.3)],
 'south': [(2.23, 1.48), (2.7, 1.28), (2.92, 1.02), (3.15, 0.68), (3.5, 0.36), (4.1, 0.39)]}


def photo_point(x, y):
    return x * MAT_SIZE[0] / FRAME_SIZE[0], (1 - y / FRAME_SIZE[1]) * MAT_SIZE[1]


def road_dashes():
    """Continuous dash spacing along the midline separating the two lanes."""
    for line in ROAD_CENTERLINES.values():
        travelled = 0.0
        for a, b in zip(line, line[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            offset = 0.0
            while offset < length - 1e-9:
                phase = (travelled + offset + 1e-9) % .23
                drawn = phase < .10
                step = min(length-offset, (.10 if drawn else .23)-phase)
                if drawn and step > .004:
                    def pixel(distance):
                        x, y = a[0]+dx*distance/length, a[1]+dy*distance/length
                        return x/MAT_SIZE[0]*FRAME_SIZE[0], (1-y/MAT_SIZE[1])*FRAME_SIZE[1]
                    yield pixel(offset), pixel(offset+step)
                offset += max(step, 1e-8)
            travelled += length


def interval(start, end, z):
    x, y = photo_point(*start)
    end_x, end_y = photo_point(*end)
    yaw = math.atan2(end_y - y, end_x - x)
    pose = f"{(x+end_x)/2:.6f} {(y+end_y)/2:.6f} {z:.6f} 0 0 {yaw:.6f}"
    return pose, math.hypot(end_x - x, end_y - y)


def box(length, width, height):
    return f"<geometry><box><size>{length:.6f} {width:.6f} {height:.6f}</size></box></geometry>"


def material(color):
    return f"<material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>"


def ellipse(radii, count):
    center_x, center_y = ROUNDABOUT_CENTER
    angles = [math.tau * i / count for i in range(count + 1)]
    return [(center_x + radii[0] * math.cos(a), center_y + radii[1] * math.sin(a)) for a in angles]


def wall(name, start, end):
    pose, length = interval(start, end, .175)
    length += .006  # Overlap neighboring ends at corners.
    solid = box(length, .022, .35)
    cardboard = name.startswith("perimeter")
    # GPU lidar looks at this surface near 27 cm. The lower pickets and the
    # plants come from the separate decorative mesh and keep their open gaps.
    surface = solid if cardboard else box(length, .022, .085)
    offset = "" if cardboard else "<pose>0 0 .098 0 0 0</pose><cast_shadows>false</cast_shadows>"
    color = "0.57 0.40 0.23" if cardboard else "0.20 0.24 0.14"
    return f"""    <model name='wall_{name}'>
      <static>true</static>
      <pose>{pose}</pose>
      <link name='wall'>
        <collision name='barrier'>{solid}</collision>
        <visual name='barrier_surface'>{offset}{surface}{material(color)}</visual>
      </link>
    </model>"""


def stripe(index, start, end, width, color):
    pose, length = interval(start, end, .003)
    return (f"        <visual name='marking_{index}'><pose>{pose}</pose>"
            f"{box(length, width, .002)}{material(color)}</visual>")


def main():
    WORLD.with_suffix('.lanes.json').write_text(json.dumps({
        'frame': 'world',
        'nominal_lane_width': LANE_WIDTH,
        'robot_width': .178,
        'centerlines': ROAD_CENTERLINES,
        'note': 'Photo-based lane geometry; painted lanes do not enforce navigation behavior.',
    }, indent=2) + '\n')
    roundabout = ellipse(ROUNDABOUT_RADII, 16)
    barriers = {**BARRIERS, "roundabout": roundabout}
    walls = [wall(f"{name}_{i:02d}", a, b) for name, path in barriers.items()
             for i, (a, b) in enumerate(zip(path, path[1:]))]
    ring = ellipse((28, 34), 48)
    markings = [(a, b, .026, "0.93 0.91 0.82") for crossing in CROSSWALKS for a, b in crossing]
    markings.extend((a, b, .012, "0.93 0.91 0.82") for a, b in zip(ring, ring[1:]))
    markings.extend((a, b, .013, "0.95 0.76 0.19") for a, b in road_dashes())
    paint = "\n".join(stripe(i, a, b, width, color) for i, (a, b, width, color) in enumerate(markings))
    WORLD.write_text(f"""<?xml version='1.0'?>
<!-- Generated by {Path(__file__).name}. Geometry traced from the handout and IMG_2637–2639. -->
<sdf version='1.9'>
  <world name='default'>
    <scene><ambient>0.64 0.64 0.62 1</ambient><background>0.77 0.77 0.74 1</background></scene>
    <light name='room_light' type='directional'>
      <diffuse>0.68 0.67 0.63 1</diffuse><specular>0.12 0.12 0.10 1</specular>
      <direction>0.14 -0.13 -1</direction><cast_shadows>true</cast_shadows>
    </light>
    <model name='ground'>
      <static>true</static><pose>0 0 -0.025 0 0 0</pose>
      <link name='ground'>
        <collision name='ground'>{box(25, 25, .05)}</collision>
        <visual name='ground_surface'>{box(25, 25, .05)}{material('0.62 0.56 0.45')}</visual>
      </link>
    </model>
    <model name='arena_mat'>
      <static>true</static>
      <link name='mat'>
        <visual name='asphalt'><pose>2.20 1.71 0.001 0 0 0</pose>
          {box(MAT_SIZE[0], MAT_SIZE[1] + .24, .002)}{material('0.12 0.12 0.13')}
        </visual>
{paint}
      </link>
    </model>
    <model name='arena_details'>
      <static>true</static>
      <link name='decorations'>
        <visual name='arena_details_mesh'>
          <visibility_flags>2</visibility_flags>
          <geometry><mesh><uri>demo_arena_details.obj</uri></mesh></geometry>
        </visual>
      </link>
    </model>
{chr(10).join(walls)}
  </world>
</sdf>
""")


if __name__ == "__main__":
    main()
