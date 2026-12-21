# SPDX-License-Identifier: LGPL-2.1-or-later
"""A spline wall that is a linear extrusion, trimmed far beyond the parameter range of its surface.

Terrain-clipped solids have such walls: the surface is a bent curve extruded along v, defined for v in [0, 1] but
used for s from -0.25 to 1.6, with a top edge that is not level. mesh.py extrapolates linearly in v there. The
triangles of that branch used to be the boundary-only triangulation of the outline: for a bent wall they cut across
the surface (the wall of a real solid came out 1 % too large and its volume 0.1 % small). They are now refined onto
the extended surface like every other spline face.

The sheet below is a half cylinder (radius 10, axis z) built from one rational quadratic spline surface, with a
bottom edge at z = -5 and a top edge that is an ellipse (the cylinder cut by the plane z = 30 + 0.2 x), split in two
edges. Its exact area is 10 * 35 * pi.
"""

from __future__ import annotations

import math

import pytest

from dxf_acis import tessellate_acis_model
from dxf_acis.mesh import parse_acis_sat

R, Z_TOP, Z_BOTTOM, SLOPE, EXTENT = 10.0, 30.0, -5.0, 0.2, 20.0
SPLIT = 1.3  # angle of the vertex that splits the top edge in two
N = math.sqrt(1.0 + SLOPE * SLOPE)
W = math.sqrt(0.5)


def wall_sat() -> str:
    lines: list[str] = []

    def add(text: str) -> int:
        lines.append(text)
        return len(lines) - 1

    body, lump, shell, face, loop = (add("") for _ in range(5))
    coedges = [add("") for _ in range(5)]
    corners = [
        (R, 0.0, Z_BOTTOM),
        (-R, 0.0, Z_BOTTOM),
        (-R, 0.0, Z_TOP - SLOPE * R),
        (R, 0.0, Z_TOP + SLOPE * R),
        (R * math.cos(SPLIT), R * math.sin(SPLIT), Z_TOP + SLOPE * R * math.cos(SPLIT)),
    ]
    points = [add(f"point $-1 {x} {y} {z} #") for x, y, z in corners]
    v = [add(f"vertex $-1 $-1 ${p} #") for p in points]
    bottom_curve = add(f"ellipse-curve $-1 0 0 {Z_BOTTOM} 0 0 1 {R} 0 0 1 I I #")
    top_curve = add(f"ellipse-curve $-1 0 0 {Z_TOP} {-SLOPE} 0 1 {R} 0 {SLOPE * R} {1.0 / N} I I #")
    side_curve = add(f"straight-curve $-1 {-R} 0 {Z_BOTTOM} 0 0 1 I I #")
    height = Z_TOP - SLOPE * R - Z_BOTTOM
    e_bottom = add(f"edge $-1 ${v[0]} 0 ${v[1]} 0 $-1 ${bottom_curve} forward @7 unknown #")
    e_right = add(f"edge $-1 ${v[1]} 0 ${v[2]} {height} $-1 ${side_curve} forward @7 unknown #")
    e_top_b = add(f"edge $-1 ${v[4]} 0 ${v[2]} 0 $-1 ${top_curve} forward @7 unknown #")
    e_top_a = add(f"edge $-1 ${v[3]} 0 ${v[4]} 0 $-1 ${top_curve} forward @7 unknown #")
    e_left = add(f"edge $-1 ${v[0]} 0 ${v[3]} {Z_TOP + SLOPE * R - Z_BOTTOM} $-1 ${side_curve} forward @7 unknown #")
    surface = add(
        "spline-surface $-1 forward { exactsur full nurbs 2 1 both open open none none 3 2\n"
        " 0 2 0.5 2 1 2\n 0 1 1 1\n"
        f" {R} 0 0 1\n {R} {R} 0 {W}\n 0 {R} 0 1\n {-R} {R} 0 {W}\n {-R} 0 0 1\n"
        f" {R} 0 {EXTENT} 1\n {R} {R} {EXTENT} {W}\n 0 {R} {EXTENT} 1\n {-R} {R} {EXTENT} {W}\n {-R} 0 {EXTENT} 1\n"
        " 0.0003936210106180817\n 0\n 0\n 0\n 0\n 0\n 0\n F 1 F 0 F 1 F 0 } I I I I #"
    )
    ring = [
        (e_bottom, "forward"),
        (e_right, "forward"),
        (e_top_b, "reversed"),
        (e_top_a, "reversed"),
        (e_left, "reversed"),
    ]
    for k, (edge, sense) in enumerate(ring):
        lines[coedges[k]] = f"coedge $-1 ${coedges[(k + 1) % 5]} ${coedges[(k - 1) % 5]} $-1 ${edge} {sense} ${loop} #"
    lines[loop] = f"loop $-1 $-1 ${coedges[0]} ${face} #"
    lines[face] = f"face $-1 $-1 ${loop} ${shell} $-1 ${surface} forward single #"
    lines[shell] = f"shell $-1 $-1 $-1 ${face} $-1 ${lump} #"
    lines[lump] = f"lump $-1 $-1 ${shell} ${body} #"
    lines[body] = f"body $-1 ${lump} $-1 $-1 #"
    header = ["700 0 1 0", "10 test-model 10 acis-7.0 24 Sun Dec 20 12:00:00 2026", "1 9.9999999999999995e-07 1e-10"]
    return "\n".join(header + lines + ["End-of-ACIS-data"]) + "\n"


def mesh_area(mesh: object) -> float:
    verts = mesh.vertices  # type: ignore[attr-defined]
    total = 0.0
    for a, b, c in mesh.faces:  # type: ignore[attr-defined]
        ab = [verts[b][i] - verts[a][i] for i in range(3)]
        ac = [verts[c][i] - verts[a][i] for i in range(3)]
        cross = (ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0])
        total += 0.5 * math.sqrt(sum(x * x for x in cross))
    return total


def test_extended_linear_extrusion_wall_follows_the_surface() -> None:
    mesh = tessellate_acis_model(
        parse_acis_sat(wall_sat()), "EXTRUDED_WALL", entity_type="SURFACE", apply_header_units=False
    )
    exact = R * (Z_TOP - Z_BOTTOM) * math.pi
    # boundary-only triangles: -0.16 %; refined onto the surface: +0.09 %
    assert mesh_area(mesh) == pytest.approx(exact, rel=1.2e-3)
    assert len(mesh.faces) > 200  # the boundary alone has 34 vertices
