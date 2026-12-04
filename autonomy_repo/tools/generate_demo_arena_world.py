#!/usr/bin/env python3
"""Generate the photographed arena from the rectified floor trace."""

import math
from pathlib import Path


WORLD = Path(__file__).resolve().parents[1] / "worlds" / "demo_arena.sdf"
# The 900 x 750 photo frame has an estimated physical span of 4.40 x 3.66 m.
FRAME_SIZE = (900, 750)
MAT_SIZE = (4.40, 3.66)

# Trace at floor level. The forecourt is bounded by the row of plants. The
# short starter divider starts near the snowman and meets the east end board.
BARRIERS = {
    "perimeter": [(14, 15), (895, 15), (895, 742), (506, 742)],
    "perimeter_west": [(14, 15), (14, 733)],
    # The long west bed stands inside the course. The lane on its outside
    # connects the back straight to the crosswalk at its tapered end.
    "west_planting": [(151, 105), (185, 101), (220, 103), (249, 116), (265, 138), (274, 168),
                      (271, 215), (258, 277), (229, 351), (210, 424), (193, 494), (164, 550),
                      (127, 601), (112, 616), (98, 608), (96, 580), (101, 543), (105, 495),
                      (106, 443), (104, 386), (104, 326), (105, 266), (105, 213), (107, 170),
                      (115, 140), (130, 117), (151, 105)],
    "north_planting": [(372, 157), (404, 144), (480, 144), (561, 145), (619, 160), (638, 190),
                       (631, 241), (596, 247), (565, 273), (543, 316), (524, 364), (502, 381),
                       (445, 375), (415, 357), (395, 325), (378, 286), (360, 236), (355, 201),
                       (361, 174), (372, 157)],
    # IMG_2639 shows the north-side fence and the driveable apron behind it.
    # IMG_2637–2639 show an open sweeping bend here. Retreat the road-facing
    # fence into the bed; the previous trace made this bend too constricted.
    "northeast_planting": [(895, 144), (869, 130), (839, 120), (805, 120), (774, 130),
                           (746, 148), (727, 171), (739, 195), (761, 214), (786, 235),
                           (808, 261), (825, 286), (847, 309), (872, 333), (885, 350), (895, 367)],
    "east_planting": [(895, 606), (778, 605), (723, 602), (699, 590), (671, 565), (646, 535),
                      (622, 503), (606, 470), (590, 441), (573, 410), (566, 384), (570, 362),
                      (588, 344), (609, 338), (630, 343), (645, 370), (670, 392), (693, 407),
                      (713, 435), (727, 464), (736, 498), (757, 533), (785, 555), (823, 570),
                      (853, 574), (895, 565)],
    "south_planting": [(14, 733), (105, 706), (169, 676), (228, 625), (289, 578), (361, 545),
                       (407, 521), (456, 502), (495, 502), (529, 520), (553, 550), (579, 593),
                       (612, 642), (642, 689), (669, 717), (700, 742)],
}
ROUNDABOUT_CENTER = (309, 421)
CROSSWALKS = (
    [((x, 143), (x, 164)) for x in range(288, 349, 15)],
    [((x, 146), (x, 166)) for x in range(659, 735, 15)],
    [((776, y), (797, y)) for y in range(615, 743, 16)],
    [((76, y), (98, y)) for y in range(641, 681, 13)],
)
YELLOW_DASHES = (
    ((275, 96), (294, 96)), ((313, 96), (332, 96)), ((666, 92), (685, 92)),
    ((716, 83), (735, 83)), ((768, 68), (788, 68)), ((817, 68), (837, 68)),
    ((319, 179), (318, 223)), ((317, 244), (316, 280)), ((572, 326), (589, 316)),
    ((600, 314), (623, 313)), ((569, 358), (567, 379)), ((566, 417), (567, 441)),
    ((572, 490), (581, 515)), ((591, 537), (602, 557)), ((617, 580), (632, 602)),
    ((645, 624), (662, 641)), ((800, 668), (831, 668)), ((850, 668), (874, 668)),
)


def photo_point(x, y):
    return x * MAT_SIZE[0] / FRAME_SIZE[0], (1 - y / FRAME_SIZE[1]) * MAT_SIZE[1]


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
    roundabout = ellipse((27, 35), 16)
    barriers = {**BARRIERS, "roundabout": roundabout}
    walls = [wall(f"{name}_{i:02d}", a, b) for name, path in barriers.items()
             for i, (a, b) in enumerate(zip(path, path[1:]))]
    ring = ellipse((55, 78), 48)
    markings = [(a, b, .026, "0.93 0.91 0.82") for crossing in CROSSWALKS for a, b in crossing]
    markings.extend((a, b, .012, "0.93 0.91 0.82") for a, b in zip(ring, ring[1:]))
    markings.extend((a, b, .013, "0.95 0.76 0.19") for a, b in YELLOW_DASHES)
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
