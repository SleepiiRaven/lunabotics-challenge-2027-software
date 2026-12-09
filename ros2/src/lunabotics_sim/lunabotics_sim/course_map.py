import math
import os
import xml.etree.ElementTree as ET


def load_walls(path):
    """Axis-aligned static boxes in a Gazebo world, as (x0, x1, y0, y1)."""
    walls = []
    for model in ET.parse(path).getroot().iter('model'):
        size = model.find('.//collision/geometry/box/size')
        pose = model.find('pose')
        if size is None or pose is None:
            continue
        x, y, _, _, _, yaw = [float(v) for v in pose.text.split()]
        sx, sy, _ = [float(v) for v in size.text.split()]
        if abs(math.sin(yaw)) > 0.99:
            sx, sy = sy, sx
        elif abs(math.sin(yaw)) > 0.01:
            continue
        walls.append((x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    return walls


def write_map(world_file, out_dir, resolution=0.05, pad=0.5):
    """Write a Nav2 occupancy map (pgm + yaml) of the world's walls.

    Returns the yaml path. The map frame is the Gazebo world frame.
    """
    walls = load_walls(world_file)
    if not walls:
        raise ValueError(f'no walls found in {world_file}')
    x0 = min(w[0] for w in walls) - pad
    y0 = min(w[2] for w in walls) - pad
    width = int(math.ceil((max(w[1] for w in walls) + pad - x0) / resolution))
    height = int(math.ceil((max(w[3] for w in walls) + pad - y0) / resolution))

    pixels = bytearray([254]) * (width * height)
    for a, b, c, d in walls:
        i0 = max(0, int(math.floor((a - x0) / resolution)))
        i1 = min(width, int(math.ceil((b - x0) / resolution)))
        j0 = max(0, int(math.floor((c - y0) / resolution)))
        j1 = min(height, int(math.ceil((d - y0) / resolution)))
        for j in range(j0, j1):
            row = (height - 1 - j) * width       # image rows run top down
            pixels[row + i0:row + i1] = bytes(i1 - i0)

    os.makedirs(out_dir, exist_ok=True)
    pgm = os.path.join(out_dir, 'obstacle_course.pgm')
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode())
        f.write(pixels)
    yaml_path = os.path.join(out_dir, 'obstacle_course.yaml')
    with open(yaml_path, 'w') as f:
        f.write(f'image: {pgm}\n'
                'mode: trinary\n'
                f'resolution: {resolution}\n'
                f'origin: [{x0:.3f}, {y0:.3f}, 0.0]\n'
                'negate: 0\n'
                'occupied_thresh: 0.65\n'
                'free_thresh: 0.25\n')
    return yaml_path
