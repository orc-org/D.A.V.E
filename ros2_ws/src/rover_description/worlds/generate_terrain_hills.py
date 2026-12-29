#!/usr/bin/env python3
"""Generate a smooth natural 3D hill mesh (STL) for terrain_hills.sdf.

Produces a 40 m x 36 m outdoor terrain (x in [-12, 28], y in [-18, 18]) featuring:
  - flat starting basin around (0, 0) for clean spawn and initialization
  - large natural asymmetric hill centered at (12, 0), summit plateau z = 2.40 m:
      * west face (facing rover): steep ~35 deg bluff (impassable)
      * south face: steep ~28 deg slope (impassable)
      * east face: moderate ~19 deg slope (high-cost climb)
      * north / north-west ridge: wide, gentle <= 13 deg natural climb to summit
  - smaller rolling secondary knoll (~0.95 m, ~13 deg) in the south-west
"""

import math
import os
import struct
import numpy as np


def _smoothstep(u: np.ndarray) -> np.ndarray:
    u = np.clip(u, 0.0, 1.0)
    return 0.5 * (1.0 + np.cos(math.pi * u))


def _angle_diff(a: np.ndarray, b: float) -> np.ndarray:
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def terrain_height(x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Evaluate smooth terrain elevation z(x, y) in meters."""
    # main asymmetric hill centered at (12.0, 0.0), summit height 2.40 m, flat top radius 2.5 m
    cx, cy, h_main, r_top = 12.0, 0.0, 2.40, 2.5
    dx, dy = x - cx, y - cy
    r = np.hypot(dx, dy)
    theta = np.arctan2(dy, dx)

    # angle-dependent horizontal run L(theta) controls slope around each face of the hill:
    #   max slope = atan(pi * h_main / (2 * L))  (pi * 2.40 / 2 = 3.770 m)
    # base steep west bluff (~35 deg at L=5.4 m), widened smoothly on north ridge (~12.5 deg),
    # east flank (~19 deg), and south flank (~27 deg)
    run = (
        4.2
        + 13.5 * np.exp(-0.5 * (_angle_diff(theta, math.radians(100.0)) / math.radians(40.0)) ** 2)
        + 6.8 * np.exp(-0.5 * (_angle_diff(theta, math.radians(0.0)) / math.radians(36.0)) ** 2)
        + 2.6 * np.exp(-0.5 * (_angle_diff(theta, math.radians(-85.0)) / math.radians(35.0)) ** 2)
    )
    z_main = h_main * _smoothstep((r - r_top) / run)

    # secondary rolling knoll in south-west (-5.5, -9.5), height 0.95 m (~13 deg slope)
    r_sw = np.hypot(x + 5.5, y + 9.5)
    z_sw = 0.95 * _smoothstep((r_sw - 1.0) / 6.0)

    # gentle natural rolling undulation across outer yard
    undul = 0.07 * np.sin(0.28 * x + 0.4) * np.cos(0.25 * y - 0.3)

    # keep the rover spawn basin around (0, 0) flat at z = 0
    r_spawn = np.hypot(x, y)
    spawn_mask = 1.0 - _smoothstep((r_spawn - 2.4) / 1.8)

    z = np.maximum(z_main, z_sw) + undul * spawn_mask
    # smoothly blend outer border to z = 0 near perimeter walls
    edge_x = np.clip((np.minimum(x - (-12.0), 28.0 - x)) / 2.0, 0.0, 1.0)
    edge_y = np.clip((np.minimum(y - (-18.0), 18.0 - y)) / 2.0, 0.0, 1.0)
    edge_mask = (0.5 - 0.5 * np.cos(math.pi * edge_x)) * (0.5 - 0.5 * np.cos(math.pi * edge_y))

    return np.maximum(0.0, z * spawn_mask * edge_mask)


def write_binary_stl(path: str, xs: np.ndarray, ys: np.ndarray, zs: np.ndarray) -> int:
    """Write a height grid (ny, nx) as a binary STL mesh with outward +Z normals."""
    ny, nx = zs.shape
    num_tris = 2 * (ny - 1) * (nx - 1)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'wb') as f:
        header = b'D.A.V.E. terrain_hills procedural mesh'
        f.write(header.ljust(80, b'\x00'))
        f.write(struct.pack('<I', num_tris))
        for j in range(ny - 1):
            for i in range(nx - 1):
                p00 = np.array([xs[i],     ys[j],     zs[j, i]],     dtype=np.float32)
                p10 = np.array([xs[i + 1], ys[j],     zs[j, i + 1]], dtype=np.float32)
                p11 = np.array([xs[i + 1], ys[j + 1], zs[j + 1, i + 1]], dtype=np.float32)
                p01 = np.array([xs[i],     ys[j + 1], zs[j + 1, i]], dtype=np.float32)
                # diagonal alternates by checkerboard to avoid directional faceting bias
                tris = ((p00, p10, p11), (p00, p11, p01)) if (i + j) % 2 == 0 else ((p00, p10, p01), (p10, p11, p01))
                for a, b, c in tris:
                    n = np.cross(b - a, c - a)
                    norm = float(np.linalg.norm(n))
                    if norm > 1e-9:
                        n = n / norm
                    f.write(struct.pack('<12fH', *n, *a, *b, *c, 0))
    return num_tris


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    out_path = os.path.join(here, 'meshes', 'terrain_hills.stl')
    xs = np.linspace(-12.0, 28.0, 81)   # 0.5 m grid spacing
    ys = np.linspace(-18.0, 18.0, 73)   # 0.5 m grid spacing
    xx, yy = np.meshgrid(xs, ys)
    zz = terrain_height(xx, yy)

    num_tris = write_binary_stl(out_path, xs, ys, zz)

    # report exact slope stats along each compass ray from the summit (12, 0)
    gy, gx = np.gradient(zz, ys[1] - ys[0], xs[1] - xs[0])
    slope_deg = np.degrees(np.arctan(np.hypot(gx, gy)))
    print(f'wrote {out_path} ({num_tris} triangles, {os.path.getsize(out_path) // 1024} KB)')
    print(f'spawn z(0,0) = {float(terrain_height(np.array([0.0]), np.array([0.0]))[0]):.4f} m, summit z(12,0) = {float(zz.max()):.3f} m')
    for label, ang_deg, r_max in [
        ('west bluff (direct from spawn)', 180.0, 8.5),
        ('south face', -85.0, 10.5),
        ('east flank (moderate climb)', 0.0, 13.5),
        ('north ridge (gentle climb)', 100.0, 18.0),
    ]:
        rs = np.linspace(2.6, r_max, 50)
        rx = 12.0 + rs * math.cos(math.radians(ang_deg))
        ry = 0.0 + rs * math.sin(math.radians(ang_deg))
        rz = terrain_height(rx, ry)
        dr = rs[1] - rs[0]
        ray_slopes = np.degrees(np.arctan(np.abs(np.gradient(rz, dr))))
        print(f'  {label:32s}: max = {ray_slopes.max():.1f} deg, mean = {ray_slopes.mean():.1f} deg, end z = {rz[-1]:.2f} m')


if __name__ == '__main__':
    main()
