"""The 3D model of the robot for the browser, made from the vendor's description (URDF and meshes).

The vendor's body has 156,000 triangles (8 MB), far more than a browser needs. The meshes are simplified once and kept in
data/robot_model/ (not in git: the vendor's package names no license). They are made again when the vendor's files change.

Reading the URDF needs only Python and `xacro` (ROS). The simplification needs Open3D, which the system's Python has, but
not the .venv of the panel, so prepare() runs this file with the system's Python.
"""
import hashlib
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from jetauto_panel.paths import DATA_DIR

DESCRIPTION = Path.home() / 'ros2_ws/src/simulations/rosorin_description'
XACRO = 'urdf/rosorin.xacro'
FOLDER = DATA_DIR / 'robot_model'
INDEX = 'model.json'
FORMAT = 1                     # count up when the written files change
SYSTEM_PYTHON = '/usr/bin/python3'

MOST_TRIANGLES = 15000         # for the largest part
SHARE = 0.25                   # of the triangles of the others
FEWEST_TRIANGLES = 600         # a part with fewer is left as it is


@dataclass
class Part:
    link: str                  # name of its tf frame
    mesh: str                  # file of the vendor
    color: str                 # '#rrggbb'
    xyz: tuple = (0.0, 0.0, 0.0)
    rpy: tuple = (0.0, 0.0, 0.0)
    scale: tuple = (1.0, 1.0, 1.0)


def numbers(text, default):
    return tuple(float(v) for v in text.split()) if text else default


def read_parts(urdf, description=DESCRIPTION):
    """The visible meshes of a URDF text."""
    root = ET.fromstring(urdf)
    named = {m.get('name'): m.find('color') for m in root.findall('material') if m.find('color') is not None}
    parts = []
    for link in root.findall('link'):
        for visual in link.findall('visual'):
            mesh = visual.find('geometry/mesh')
            if mesh is None:
                continue
            material, origin = visual.find('material'), visual.find('origin')
            color = None
            if material is not None:
                color = material.find('color')
                color = named.get(material.get('name')) if color is None else color
            rgb = numbers(color.get('rgba') if color is not None else None, (0.8, 0.8, 0.8, 1.0))[:3]
            parts.append(Part(
                link=link.get('name'),
                mesh=str(mesh_path(mesh.get('filename'), description)),
                color='#%02x%02x%02x' % tuple(round(255 * min(1.0, max(0.0, c))) for c in rgb),
                xyz=numbers(origin.get('xyz') if origin is not None else None, (0.0,) * 3),
                rpy=numbers(origin.get('rpy') if origin is not None else None, (0.0,) * 3),
                scale=numbers(mesh.get('scale'), (1.0,) * 3)))
    return parts


def mesh_path(name, description=DESCRIPTION):
    """The vendor's names: package://rosorin_description/meshes/... or file:///.../share/rosorin_description/meshes/..."""
    before, found, rest = name.rpartition('rosorin_description/meshes/')
    if found:
        return Path(description) / 'meshes' / rest
    return Path(name.removeprefix('file://'))


def placement(part):
    """4 x 4 matrix of the mesh in the frame of its link."""
    (r, p, y), m = part.rpy, np.eye(4)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    m[:3, :3] = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                          [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                          [-sp, cp * sr, cp * cr]]) * np.array(part.scale)
    m[:3, 3] = part.xyz
    return m


def describe(description=DESCRIPTION):
    """The parts of the present robot (the machine type comes from the environment, as for the robot stack)."""
    result = subprocess.run(['xacro', str(Path(description) / XACRO)], capture_output=True, text=True, timeout=60)
    if result.returncode != 0:
        raise RuntimeError(f'xacro: {result.stderr.strip()[-300:]}')
    parts = read_parts(result.stdout, description)
    if not parts:
        raise RuntimeError('The robot description has no meshes')
    return parts


def fingerprint(parts):
    """Changes when a part or one of the vendor's files changes."""
    h = hashlib.sha256(str(FORMAT).encode())
    for part in parts:
        file = Path(part.mesh).stat()
        h.update(json.dumps([asdict(part), file.st_size, file.st_mtime_ns]).encode())
    return h.hexdigest()[:16]


def read_index(folder=FOLDER):
    """{'version', 'parts': [{'link', 'file', 'color'}]} of the prepared model, None if there is none."""
    try:
        index = json.loads((Path(folder) / INDEX).read_text())
        complete = all((Path(folder) / p['file']).exists() for p in index['parts'])
        return index if complete else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def prepare(folder=FOLDER, description=DESCRIPTION):
    """Makes the model if there is none or if the vendor's files have changed (some seconds). Returns its index."""
    parts = describe(description)
    version = fingerprint(parts)
    index = read_index(folder)
    if index is not None and index['version'] == version:
        return index
    result = subprocess.run([SYSTEM_PYTHON, __file__, str(folder)], capture_output=True, text=True, timeout=300,
                            input=json.dumps({'version': version, 'parts': [asdict(p) for p in parts]}),
                            env={**os.environ, 'PYTHONPATH': str(Path(__file__).resolve().parents[2])})
    index = read_index(folder)
    if result.returncode != 0 or index is None or index['version'] != version:
        raise RuntimeError(f'The robot model could not be made: {result.stderr.strip()[-300:]}')
    return index


def convert(folder, version, parts):
    """Runs in the system's Python: writes the simplified meshes, the index last."""
    import open3d as o3d
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    listed = []
    for part in parts:
        mesh = o3d.io.read_triangle_mesh(part.mesh)
        if not len(mesh.triangles):
            raise RuntimeError(f'{part.mesh} is empty or not readable')
        mesh.transform(placement(part))
        mesh.merge_close_vertices(1e-6)
        mesh.remove_degenerate_triangles()
        n = len(mesh.triangles)
        if n > FEWEST_TRIANGLES:
            mesh = mesh.simplify_quadric_decimation(min(MOST_TRIANGLES, max(FEWEST_TRIANGLES, int(n * SHARE))))
        mesh.compute_triangle_normals()
        name = f'{len(listed):02d}_{part.link}.stl'
        if not o3d.io.write_triangle_mesh(str(folder / name), mesh):
            raise RuntimeError(f'{folder / name} could not be written')
        listed.append({'link': part.link, 'file': name, 'color': part.color})
    (folder / INDEX).write_text(json.dumps({'version': version, 'parts': listed}, indent=1))


if __name__ == '__main__':
    order = json.load(sys.stdin)
    convert(sys.argv[1], order['version'], [Part(**p) for p in order['parts']])
