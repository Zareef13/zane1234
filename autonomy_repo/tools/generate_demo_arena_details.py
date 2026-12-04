#!/usr/bin/env python3
"""Build the visual mesh for the photographed arena from its SDF wall trace."""

from collections import defaultdict
import math
from pathlib import Path
import random
from xml.etree import ElementTree

from generate_demo_arena_world import BARRIERS, WORLD, photo_point

MESH_NAME = "demo_arena_details"
MATERIALS = {
    "fence": (0.92, 0.89, 0.80),
    "tape": (0.11, 0.10, 0.09),
    "metal": (0.50, 0.48, 0.45),
    "white_paint": (0.95, 0.93, 0.83),
    "yellow_paint": (0.98, 0.74, 0.16),
    "mat_seam": (0.16, 0.16, 0.16),
    "pot": (0.13, 0.10, 0.09),
    "terracotta": (0.48, 0.25, 0.13),
    "soil": (0.18, 0.12, 0.07),
    "pine": (0.11, 0.24, 0.15),
    "fern": (0.23, 0.43, 0.15),
    "leaves": (0.42, 0.60, 0.19),
    "new_growth": (0.62, 0.63, 0.27),
    "red_growth": (0.49, 0.27, 0.14),
    "cut_wood": (0.75, 0.56, 0.34),
}

# Pot clusters traced from the handout and the three closer views. Coordinates
# here use the 900-by-750 rectified photo frame, with the origin at the top left.
POT_CLUSTERS = {'west': [(175, 159),
          (195, 151),
          (215, 155),
          (223, 175),
          (231, 199),
          (175, 191),
          (227, 235),
          (179, 227),
          (207, 275),
          (191, 319),
          (171, 363),
          (163, 403),
          (159, 443),
          (155, 475),
          (151, 503),
          (171, 459),
          (171, 423),
          (191, 343)],
 'north': [(397, 186),
           (425, 170),
           (449, 174),
           (485, 170),
           (513, 174),
           (545, 178),
           (569, 186),
           (589, 198),
           (569, 218),
           (545, 234),
           (529, 258),
           (513, 282),
           (497, 302),
           (473, 310),
           (441, 298),
           (417, 270),
           (397, 230)],
 'northeast': [(775, 175),
               (807, 163),
               (843, 163),
               (875, 175),
               (783, 203),
               (811, 231),
               (835, 267),
               (851, 295),
               (879, 323),
               (883, 343),
               (879, 291),
               (863, 251),
               (847, 219)],
 'east': [(638, 408),
          (654, 396),
          (674, 420),
          (694, 444),
          (710, 464),
          (730, 500),
          (746, 532),
          (762, 556),
          (794, 584),
          (830, 592),
          (870, 592),
          (726, 564),
          (706, 544),
          (682, 520),
          (666, 484),
          (650, 452),
          (730, 520)],
 'south': [(62, 774),
           (138, 754),
           (194, 722),
           (230, 694),
           (278, 654),
           (318, 626),
           (354, 606),
           (386, 582),
           (426, 578),
           (458, 566),
           (494, 566),
           (518, 582),
           (538, 618),
           (562, 658),
           (586, 698),
           (610, 738),
           (642, 734)],
 'roundabout': [(326, 407), (335, 424), (319, 428)]}


class Mesh:
    def __init__(self):
        self.vertices = []
        self.normals = []
        self.normal_ids = {}
        self.faces = defaultdict(list)

    def add(self, points, faces, material, pose):
        x, y, z, yaw = pose
        cos, sin = math.cos(yaw), math.sin(yaw)
        vertices = [(x + a*cos - b*sin, y + a*sin + b*cos, z + c) for a, b, c in points]
        first = len(self.vertices) + 1
        self.vertices.extend(vertices)
        for face in faces:
            a, b, c = (vertices[i] for i in face[:3])
            u = tuple(b[i] - a[i] for i in range(3))
            v = tuple(c[i] - a[i] for i in range(3))
            normal = (u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0])
            length = math.hypot(*normal)
            direction = tuple(round(value / length, 5) for value in normal)
            if direction not in self.normal_ids:
                self.normals.append(direction)
                self.normal_ids[direction] = len(self.normals)
            index = self.normal_ids[direction]
            self.faces[material].append(tuple(f"{first + i}//{index}" for i in face))

    def box(self, pose, size, material):
        x, y, z = (axis / 2 for axis in size)
        face = [(-x, -y), (x, -y), (x, y), (-x, y)]
        points = [(a, b, height) for height in (-z, z) for a, b in face]
        faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        self.add(points, faces, material, pose)

    def frustum(self, pose, radii, height, material, sides=8):
        angles = [math.tau * i / sides for i in range(sides)]
        points = [(radius * math.cos(a), radius * math.sin(a), z)
                  for radius, z in zip(radii, (0, height)) for a in angles]
        faces = [tuple(reversed(range(sides))), tuple(range(sides, 2*sides))]
        faces.extend((i, (i+1) % sides, (i+1) % sides + sides, i + sides) for i in range(sides))
        self.add(points, faces, material, pose)

    def line(self, a, b, width, z, material, thickness=0.001):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length > 0.0:
            self.box(((a[0]+b[0])/2, (a[1]+b[1])/2, z, math.atan2(dy, dx)),
                     (length, width, thickness), material)

    def write(self):
        with WORLD.with_name(MESH_NAME + ".obj").open("w") as out:
            out.write(f"# Generated by {Path(__file__).name}\nmtllib {MESH_NAME}.mtl\n")
            for vertex in self.vertices:
                out.write("v {:.5f} {:.5f} {:.5f}\n".format(*vertex))
            for normal in self.normals:
                out.write("vn {:.5f} {:.5f} {:.5f}\n".format(*normal))
            for material, faces in self.faces.items():
                out.write(f"g {material}\nusemtl {material}\n")
                for face in faces:
                    out.write("f " + " ".join(face) + "\n")
        with WORLD.with_name(MESH_NAME + ".mtl").open("w") as out:
            blocks = []
            for material, rgb in MATERIALS.items():
                color = " ".join(map(str, rgb))
                blocks.append(f"newmtl {material}\nKa {color}\nKd {color}\nKs 0.04 0.04 0.04\nillum 2")
            out.write("\n\n".join(blocks) + "\n")


def add_fences(mesh, walls):
    for wall in walls:
        name = wall.get("name")
        x, y, _, _, _, yaw = map(float, wall.findtext("pose").split())
        length = float(wall.findtext("./link/collision/geometry/box/size").split()[0])
        if name.startswith("wall_perimeter_"):
            if name.endswith(("00", "01", "02")):
                for offset in (-length / 4, length / 4):
                    cx, cy = x + offset * math.cos(yaw), y + offset * math.sin(yaw)
                    mesh.box((cx, cy, .345, yaw), (.055, .032, .018), "tape")
                    mesh.box((cx, cy, .310, yaw), (.055, .026, .075), "tape")
                    mesh.box((cx, cy, .014, yaw), (.044, .098, .020), "metal")
            if name not in ("wall_perimeter_00", "wall_perimeter_west_00"):
                continue
        if name.startswith("wall_roundabout_"):
            continue
        for rail_height in (.057, .119):
            mesh.box((x, y, rail_height, yaw), (length, .037, .016), "fence")
        count = max(1, round((length - .006) / .034))
        for i in range(count):
            offset = ((i + .5) / count - .5) * (length - .006)
            center = (x + offset * math.cos(yaw), y + offset * math.sin(yaw))
            mesh.box((*center, .083, yaw), (.016, .043, .166), "fence")
            points = [(-.008, -.0215, 0), (.008, -.0215, 0), (0, -.0215, .022),
                      (-.008, .0215, 0), (.008, .0215, 0), (0, .0215, .022)]
            faces = [(0, 1, 2), (3, 5, 4), (0, 3, 4, 1), (1, 4, 5, 2), (2, 5, 3, 0)]
            mesh.add(points, faces, "fence", (*center, .166, yaw))


def add_road_paint(mesh):
    # Derive white road edges from the same boundaries as the collision walls.
    # Their previous independent trace left painted lines inside the new lanes.
    for name, path in BARRIERS.items():
        if not name.endswith("_planting"):
            continue
        points = [photo_point(*p) for p in path]
        polygon = points if name != "south_planting" else points + [photo_point(14, 790)]
        area = sum(a[0]*b[1] - a[1]*b[0] for a, b in zip(polygon, polygon[1:] + polygon[:1]))
        sign = 1 if area > 0 else -1
        for a, b in zip(points, points[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            nx, ny = sign*.032*dy/length, -sign*.032*dx/length
            mesh.line((a[0]+nx, a[1]+ny), (b[0]+nx, b[1]+ny), .010, .004, "white_paint")
    for x in (1.10, 2.20, 3.30):
        mesh.line((x, .02), (x, 3.64), .004, .0025, "mat_seam")


def add_plants(mesh):
    rng = random.Random(174)
    for cluster, points in POT_CLUSTERS.items():
        for i, location in enumerate(points):
            x, y = photo_point(*location)
            z = .003
            pot_radius = rng.uniform(.025, .040)
            pot_height = rng.uniform(.043, .061)
            yaw = rng.uniform(0, math.tau)
            pot_color = "terracotta" if i % 7 == 0 else "pot"
            mesh.frustum((x, y, z, yaw), (.72 * pot_radius, pot_radius), pot_height, pot_color)
            mesh.frustum((x, y, z + pot_height - .007, yaw), (pot_radius * 1.10, pot_radius * 1.10),
                         .010, pot_color)
            mesh.frustum((x, y, z + pot_height + .003, yaw), (pot_radius, pot_radius), .002, "soil")
            height = rng.uniform(.18, .31)
            base = z + pot_height
            if (cluster == "roundabout" and i == 0) or i % 6 == 4:
                mesh.frustum((x, y, base, yaw), (.011, .008), height, "cut_wood", sides=6)
                for layer in range(3):
                    radius = height * (.34 - .07 * layer)
                    mesh.frustum((x, y, base + height * (.20 + .27 * layer), yaw + layer),
                                 (radius, .002), height * .49, "pine" if layer < 2 else "fern", sides=7)
                continue
            if i % 3 == 1:
                for layer, radius in enumerate((.056, .071, .051)):
                    mesh.frustum((x, y, base + .027 * layer, yaw + layer),
                                 (radius, radius * .63), .043, ("pine", "fern", "leaves")[layer], sides=7)
            for leaf in range(10):
                angle = yaw + math.tau * leaf / 10
                reach = height * rng.uniform(.26, .43)
                tip = (reach * math.cos(angle), reach * math.sin(angle), height * rng.uniform(.64, 1.16))
                width = height * rng.uniform(.042, .079)
                dx, dy = width * math.sin(angle), -width * math.cos(angle)
                mx, my, mz = (tip[0] * .53, tip[1] * .53, tip[2] * .69)
                points = [(0, 0, 0), (mx+dx, my+dy, mz), (mx, my, mz+.009),
                          (mx-dx, my-dy, mz), tip]
                color = ("fern", "leaves", "new_growth", "pine", "red_growth")[
                    (i + leaf) % (5 if i % 9 == 0 else 4)]
                faces = [(0, 1, 2), (0, 2, 3), (1, 4, 2), (2, 4, 3)]
                mesh.add(points, faces + [tuple(reversed(face)) for face in faces], color, (x, y, base, 0))


def add_snowman(mesh):
    x, y = photo_point(449, 692)
    # This decoration stands outside the driving lane in the close photos.
    for z, radius, height in [(.003, .044, .071), (.070, .033, .057), (.124, .024, .043)]:
        mesh.frustum((x, y, z, .1), (radius * .65, radius), height * .37, "fence")
        mesh.frustum((x, y, z + height * .37, .1), (radius, radius * .62), height * .63, "fence")
    mesh.frustum((x, y, .166, .1), (.030, .030), .008, "tape")
    mesh.frustum((x, y, .173, .1), (.021, .018), .019, "tape")
    mesh.box((x + .021, y, .122, 0), (.020, .032, .013), "red_growth")


def main():
    tree = ElementTree.parse(WORLD)
    walls = [model for model in tree.findall("./world/model") if model.get("name", "").startswith("wall_")]
    mesh = Mesh()
    add_fences(mesh, walls)
    add_road_paint(mesh)
    add_plants(mesh)
    add_snowman(mesh)
    mesh.write()


if __name__ == "__main__":
    main()
