"""Rasterize a horizontal slice of the academy mesh and its box obstacles."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1] / 'src'
DESCRIPTION = ROOT / 'academy_robot_description'
MAPS = ROOT / 'academy_robot_bringup' / 'maps'
RESOLUTION = 0.05
SLICE_HEIGHT = 0.20


def mesh_segments(mesh, pose):
    vertices = []
    for line in mesh.read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'v':
            x, y, z = map(float, fields[1:4])
            tx, ty, tz, _, _, yaw = pose
            vertices.append((tx + x * math.cos(yaw) - y * math.sin(yaw),
                             ty + x * math.sin(yaw) + y * math.cos(yaw), tz + z))
        elif fields[0] == 'f':
            face = [vertices[int(field.split('/')[0]) - 1] for field in fields[1:]]
            intersections = []
            for a, b in zip(face, face[1:] + face[:1]):
                if (a[2] < SLICE_HEIGHT) != (b[2] < SLICE_HEIGHT):
                    ratio = (SLICE_HEIGHT - a[2]) / (b[2] - a[2])
                    intersections.append(tuple(a[i] + ratio * (b[i] - a[i]) for i in (0, 1)))
            yield from zip(intersections[::2], intersections[1::2])


def main():
    world = ET.parse(DESCRIPTION / 'worlds' / 'edges_academy.world')
    building = world.find(".//model[@name='edges_center']")
    pose = [float(value) for value in building.findtext('pose').split()]
    mesh = DESCRIPTION / 'models' / 'edges_center' / 'edges_center.obj'
    segments = list(mesh_segments(mesh, pose))
    xs, ys = zip(*(point for pair in segments for point in pair))
    x0, y0 = math.floor(min(xs)) - 1, math.floor(min(ys)) - 1
    width = math.ceil((max(xs) + 1 - x0) / RESOLUTION)
    height = math.ceil((max(ys) + 1 - y0) / RESOLUTION)
    image = Image.new('L', (width, height), 254)
    draw = ImageDraw.Draw(image)

    def pixel(point):
        x, y = point
        return int((x - x0) / RESOLUTION), height - 1 - int((y - y0) / RESOLUTION)

    for a, b in segments:
        draw.line((pixel(a), pixel(b)), fill=0, width=2)
    for model in world.findall('.//model'):
        size = model.findtext('link/collision/geometry/box/size')
        if size is None:
            continue
        x, y, z, _, _, yaw = map(float, model.findtext('pose').split())
        width_m, depth_m, height_m = map(float, size.split())
        if abs(z - SLICE_HEIGHT) > height_m / 2:
            continue
        corners = [pixel((x + dx * math.cos(yaw) - dy * math.sin(yaw),
                          y + dx * math.sin(yaw) + dy * math.cos(yaw)))
                   for dx, dy in [(-width_m / 2, -depth_m / 2), (width_m / 2, -depth_m / 2),
                                  (width_m / 2, depth_m / 2), (-width_m / 2, depth_m / 2)]]
        draw.polygon(corners, fill=0)
    image.save(MAPS / 'academy.pgm')
    (MAPS / 'academy.yaml').write_text(
        f'image: academy.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{x0}, {y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
    )


if __name__ == '__main__':
    main()
