#!/usr/bin/env python3
"""
Mass properties of the Puma 560 links computed from their STL meshes.

Every link is treated as a solid body of uniform density that has the given
mass.  The result (centre of mass and the full inertia tensor about it, both
expressed in the URDF link frame) is what is pasted into
urdf/puma560.xacro.  Run it again after changing a mass or a visual origin:

    python3 tools/mesh_inertia.py            # prints xacro property lines
    python3 tools/mesh_inertia.py --check    # also prints sanity figures
"""

import argparse
import math
import struct
from pathlib import Path

import numpy as np

MESH_DIR = Path(__file__).resolve().parents[2] / 'basic_robot' / 'meshes'
INCH = 0.0254

# link -> (mass [kg], visual origin xyz, visual origin rpy), same origins as
# the visuals in urdf/puma560.xacro.
LINKS = {
    1: (2.6, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)),
    2: (1.9, (0.0, 0.0, -0.1), (0.0, 0.0, 0.0)),
    3: (1.6, (0.0, 0.0, 0.0435), (0.0, 0.0, 0.0)),
    4: (1.3, (0.0, 0.0, -0.0406), (0.0, 0.0, 0.0)),
    5: (0.4, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)),
    6: (0.2, (0.0, 0.0, 0.0), (math.pi, 0.0, math.pi / 2)),
    7: (0.1, (0.0, 0.0, -0.010), (0.0, 0.0, 0.0)),
}


def load_stl(path):
    data = path.read_bytes()
    count = struct.unpack('<I', data[80:84])[0]
    tri = np.frombuffer(
        data[84:84 + 50 * count],
        dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return tri['v'].astype(np.float64) * INCH


def rotation_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def mass_properties(tris, mass):
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    vol_i = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0
    volume = vol_i.sum()
    centroid = (vol_i[:, None] * (a + b + c) / 4.0).sum(axis=0) / volume
    # integral of x x^T over each tetrahedron (origin, a, b, c)
    s = a + b + c
    cov = (vol_i / 20.0)[:, None, None] * (
        np.einsum('ni,nj->nij', a, a) + np.einsum('ni,nj->nij', b, b)
        + np.einsum('ni,nj->nij', c, c) + np.einsum('ni,nj->nij', s, s))
    cov = cov.sum(axis=0)
    rho = mass / volume
    cov_com = rho * cov - mass * np.outer(centroid, centroid)
    inertia = np.trace(cov_com) * np.eye(3) - cov_com
    return volume, centroid, inertia


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    for num, (mass, xyz, rpy) in LINKS.items():
        tris = load_stl(MESH_DIR / f'puma_link{num}.stl')
        rot = rotation_rpy(*rpy)
        tris = tris @ rot.T + np.array(xyz)
        volume, com, inertia = mass_properties(tris, mass)
        if volume < 0:
            volume, inertia = -volume, inertia
        ev = np.linalg.eigvalsh(inertia)
        print(f'<!-- link{num}: mass {mass} kg, mesh volume {abs(volume):.5f} m3 -->')
        print(f'  com   = {com[0]:.5f} {com[1]:.5f} {com[2]:.5f}')
        print('  ixx={:.5e} ixy={:.5e} ixz={:.5e} iyy={:.5e} iyz={:.5e} izz={:.5e}'.format(
            inertia[0, 0], inertia[0, 1], inertia[0, 2],
            inertia[1, 1], inertia[1, 2], inertia[2, 2]))
        if args.check:
            ok = ev[0] > 0 and ev[0] + ev[1] >= ev[2]
            print(f'  principal moments {ev}, triangle inequality: {ok}')


if __name__ == '__main__':
    main()
