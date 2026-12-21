# SPDX-License-Identifier: LGPL-2.1-or-later
"""Regression tests for Issue #9 (B-rep void shell subtraction & SPHERE_SHELL)
and Issue #10 (stopping second ShapeFix_Shape pass from reversing solids)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import pytest

from dxf_acis.mesh import extract_dxf_3dsolids, parse_acis_sat
from dxf_acis.occt_brep import build_occt_shape_from_model

FIXTURES_DIR = Path(__file__).resolve().parent / "fixtures"

try:
    import OCP.BRepAlgoAPI
    import OCP.BRepCheck  # noqa: F401

    HAS_OCP = True
except ImportError:
    HAS_OCP = False

pytestmark = pytest.mark.skipif(not HAS_OCP, reason="cadquery-ocp (OCP) not installed")


class _SatBuilder:
    """Minimal ACIS 7.00 SAT builder for exact analytic B-rep regression models."""

    def __init__(self) -> None:
        self.lines: list[str] = []

    def add(self, text: str) -> int:
        idx = len(self.lines)
        self.lines.append(text)
        return idx

    def _add_box_shell(
        self,
        x0: float,
        y0: float,
        z0: float,
        x1: float,
        y1: float,
        z1: float,
        lump_id: int,
        next_shell: int = -1,
    ) -> int:
        shell_id = self.add("")
        corners = [
            (x0, y0, z0),
            (x1, y0, z0),
            (x1, y1, z0),
            (x0, y1, z0),
            (x0, y0, z1),
            (x1, y0, z1),
            (x1, y1, z1),
            (x0, y1, z1),
        ]
        pt_ids = [self.add(f"point $-1 {x} {y} {z} #") for x, y, z in corners]
        v_ids = [self.add(f"vertex $-1 $-1 ${pid} #") for pid in pt_ids]

        # 6 outward-facing quads (vertices ordered CCW viewed from outside)
        quads = [
            ((0, 3, 2, 1), (x0, y0, z0), (0, 0, -1), (1, 0, 0)),  # bottom
            ((4, 5, 6, 7), (x0, y0, z1), (0, 0, 1), (1, 0, 0)),  # top
            ((0, 1, 5, 4), (x0, y0, z0), (0, -1, 0), (1, 0, 0)),  # front
            ((2, 3, 7, 6), (x0, y1, z0), (0, 1, 0), (1, 0, 0)),  # back
            ((0, 4, 7, 3), (x0, y0, z0), (-1, 0, 0), (0, 1, 0)),  # left
            ((1, 2, 6, 5), (x1, y0, z0), (1, 0, 0), (0, 1, 0)),  # right
        ]
        edge_cache: dict[tuple[int, int], int] = {}

        def get_edge(a: int, b: int) -> tuple[int, str]:
            if (a, b) in edge_cache:
                return edge_cache[(a, b)], "forward"
            if (b, a) in edge_cache:
                return edge_cache[(b, a)], "reversed"
            pa, pb = corners[a], corners[b]
            dx, dy, dz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            ln = math.sqrt(dx * dx + dy * dy + dz * dz)
            cid = self.add(f"straight-curve $-1 {pa[0]} {pa[1]} {pa[2]} {dx / ln} {dy / ln} {dz / ln} I I #")
            eid = self.add(f"edge $-1 ${v_ids[a]} 0 ${v_ids[b]} {ln} $-1 ${cid} forward @7 unknown #")
            edge_cache[(a, b)] = eid
            return eid, "forward"

        face_ids: list[int] = []
        for idx_q in range(len(quads)):
            face_ids.append(self.add(""))

        for idx_q, (verts, origin, normal, uvec) in enumerate(quads):
            fid = face_ids[idx_q]
            next_f = face_ids[idx_q + 1] if idx_q + 1 < len(face_ids) else -1
            surf_id = self.add(
                f"plane-surface $-1 {origin[0]} {origin[1]} {origin[2]} "
                f"{normal[0]} {normal[1]} {normal[2]} {uvec[0]} {uvec[1]} {uvec[2]} "
                "forward_v I I I I #"
            )
            loop_id = self.add("")
            co_ids = [self.add("") for _ in range(4)]
            for k in range(4):
                a, b = verts[k], verts[(k + 1) % 4]
                eid, sense = get_edge(a, b)
                nxt_c = co_ids[(k + 1) % 4]
                prv_c = co_ids[(k - 1) % 4]
                self.lines[co_ids[k]] = f"coedge $-1 ${nxt_c} ${prv_c} $-1 ${eid} {sense} ${loop_id} # "
            self.lines[loop_id] = f"loop $-1 $-1 ${co_ids[0]} ${fid} #"
            self.lines[fid] = f"face $-1 ${next_f} ${loop_id} ${shell_id} $-1 ${surf_id} forward single #"

        self.lines[shell_id] = f"shell $-1 ${next_shell} $-1 ${face_ids[0]} $-1 ${lump_id} #"
        return shell_id

    def _add_sphere_shell(
        self,
        cx: float,
        cy: float,
        cz: float,
        radius: float,
        lump_id: int,
        next_shell: int = -1,
    ) -> int:
        surf_id = self.add(f"sphere-surface $-1 {cx} {cy} {cz} {radius} 0 0 1 1 0 0 forward_v I I I I #")
        face_id = self.add("")
        shell_id = self.add(f"shell $-1 ${next_shell} $-1 ${face_id} $-1 ${lump_id} #")
        self.lines[face_id] = f"face $-1 $-1 $-1 ${shell_id} $-1 ${surf_id} forward single #"
        return shell_id

    def _add_torus_shell(
        self,
        cx: float,
        cy: float,
        cz: float,
        major_r: float,
        minor_r: float,
        lump_id: int,
        next_shell: int = -1,
    ) -> int:
        surf_id = self.add(f"torus-surface $-1 {cx} {cy} {cz} 0 0 1 {major_r} {minor_r} 1 0 0 forward_v I I I I #")
        face_id = self.add("")
        shell_id = self.add(f"shell $-1 ${next_shell} $-1 ${face_id} $-1 ${lump_id} #")
        self.lines[face_id] = f"face $-1 $-1 $-1 ${shell_id} $-1 ${surf_id} forward single #"
        return shell_id

    def build(self, lump_specs: list[list[tuple[str, tuple[float, ...]]]]) -> str:
        body_id = self.add("")
        lump_ids = [self.add("") for _ in lump_specs]
        for li, shells in enumerate(lump_specs):
            lid = lump_ids[li]
            next_l = lump_ids[li + 1] if li + 1 < len(lump_ids) else -1
            next_sh = -1
            for kind, params in reversed(shells):
                if kind == "box":
                    next_sh = self._add_box_shell(*params, lump_id=lid, next_shell=next_sh)
                elif kind == "sphere":
                    next_sh = self._add_sphere_shell(*params, lump_id=lid, next_shell=next_sh)
                elif kind == "torus":
                    next_sh = self._add_torus_shell(*params, lump_id=lid, next_shell=next_sh)
                else:
                    raise ValueError(f"Unknown shell kind: {kind}")
            self.lines[lid] = f"lump $-1 ${next_l} ${next_sh} ${body_id} #"
        self.lines[body_id] = f"body $-1 ${lump_ids[0]} $-1 $-1 #"
        header = [
            "700 0 1 0",
            "10 test-model 10 acis-7.0 24 Sun Dec 20 12:00:00 2026",
            "1 9.9999999999999995e-07 1e-10",
        ]
        return "\n".join(header + self.lines + ["End-of-ACIS-data"]) + "\n"


def _signed_vol_and_centroid(shape: Any) -> tuple[float, tuple[float, float, float]]:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    c = props.CentreOfMass()
    return float(props.Mass()), (float(c.X()), float(c.Y()), float(c.Z()))


def _common_volume_with_box(shape: Any, x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> float:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    probe = BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Solid()
    common = BRepAlgoAPI_Common(shape, probe)
    common.Build()
    assert common.IsDone()
    vol, _ = _signed_vol_and_centroid(common.Shape())
    return abs(vol)


def _solid_signed_volumes(shape: Any) -> list[float]:
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    vols: list[float] = []
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        v, _ = _signed_vol_and_centroid(exp.Current())
        vols.append(v)
        exp.Next()
    return vols


def test_void_box_subtracts_cavity_and_boolean_common_is_zero() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (40, 0, 0, 60, 20, 20)),
                ("box", (44, 5, 6, 52, 12, 16)),
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="VOID_BOX")
    assert res.is_solid and res.is_valid_brep
    vol, centroid = _signed_vol_and_centroid(res.shape)
    assert abs(vol - 7440.0) < 1e-3, f"expected 7440.0, got {vol}"
    # Analytical centroid of 8000 at (50,10,10) minus 560 at (48,8.5,11)
    exp_cx = (8000 * 50.0 - 560 * 48.0) / 7440.0
    exp_cy = (8000 * 10.0 - 560 * 8.5) / 7440.0
    exp_cz = (8000 * 10.0 - 560 * 11.0) / 7440.0
    assert abs(centroid[0] - exp_cx) < 1e-3
    assert abs(centroid[1] - exp_cy) < 1e-3
    assert abs(centroid[2] - exp_cz) < 1e-3
    assert _common_volume_with_box(res.shape, 45, 6, 7, 51, 11, 15) < 1e-4


def test_void_sphere_subtracts_spherical_cavity() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (0, 0, 0, 20, 20, 20)),
                ("sphere", (10, 10, 10, 5)),
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="VOID_SPHERE")
    assert res.is_solid and res.is_valid_brep
    expected = 8000.0 - (4.0 / 3.0) * math.pi * (5.0**3)
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert abs(vol - expected) < 1e-2, f"expected {expected:.4f}, got {vol:.4f}"
    assert _common_volume_with_box(res.shape, 8, 8, 8, 12, 12, 12) < 1e-4


def test_two_voids_subtracts_both_cavities() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (0, 0, 0, 20, 20, 20)),
                ("box", (2, 2, 2, 8, 8, 12)),  # 6*6*10 = 360
                ("box", (11, 11, 2, 17, 17, 12)),  # 6*6*10 = 360
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="TWO_VOIDS")
    assert res.is_solid and res.is_valid_brep
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert abs(vol - 7280.0) < 1e-3
    assert _common_volume_with_box(res.shape, 3, 3, 3, 7, 7, 11) < 1e-4
    assert _common_volume_with_box(res.shape, 12, 12, 3, 16, 16, 11) < 1e-4


def test_void_with_island_two_lumps() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (0, 0, 0, 20, 20, 20)),  # 8000
                ("box", (3, 3, 3, 17, 17, 17)),  # -2744 -> 5256
            ],
            [
                ("box", (8, 8, 8, 12, 12, 13)),  # +80 island -> total 5336
            ],
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="VOID_WITH_ISLAND")
    assert res.is_solid and res.is_valid_brep
    vols = _solid_signed_volumes(res.shape)
    assert len(vols) == 2
    assert all(v > 0.0 for v in vols), f"expected all positive solids, got {vols}"
    assert abs(sum(vols) - 5336.0) < 1e-3
    # Cavity gap is empty; island core is solid
    assert _common_volume_with_box(res.shape, 4, 4, 4, 6, 6, 6) < 1e-4
    assert abs(_common_volume_with_box(res.shape, 9, 9, 9, 11, 11, 12) - 12.0) < 1e-3


def test_voids_edge_touch_subtracts_both_cavities() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (0, 0, 0, 20, 20, 20)),
                ("box", (2, 2, 2, 9, 9, 9)),  # 343
                ("box", (9, 9, 2, 16, 16, 9)),  # 343, shares vertical edge at x=9, y=9
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="VOIDS_EDGE_TOUCH")
    assert res.is_solid and res.is_valid_brep
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert abs(vol - 7314.0) < 1e-3, f"expected 7314.0, got {vol}"


def test_sphere_shell_hollow_ball() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("sphere", (0, 0, 0, 9)),
                ("sphere", (0, 0, 0, 6)),
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="SPHERE_SHELL")
    assert res.shape is not None
    assert res.is_solid and res.is_valid_brep
    expected = (4.0 / 3.0) * math.pi * (9.0**3 - 6.0**3)
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert abs(vol - expected) < 1e-2, f"expected {expected:.4f}, got {vol:.4f}"
    assert _common_volume_with_box(res.shape, -2, -2, -2, 2, 2, 2) < 1e-4


def test_void_torus_subtracts_toroidal_cavity() -> None:
    sat = _SatBuilder().build(
        [
            [
                ("box", (-10, -10, -10, 10, 10, 10)),
                ("torus", (0, 0, 0, 5, 2)),
            ]
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="VOID_TORUS")
    assert res.is_solid and res.is_valid_brep
    expected = 8000.0 - 2.0 * (math.pi**2) * 5.0 * (2.0**2)
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert abs(vol - expected) < 1e-1, f"expected {expected:.4f}, got {vol:.4f}"


def test_shapefix_shape_reversal_guarded_single_solid(monkeypatch: pytest.MonkeyPatch) -> None:
    import OCP.ShapeFix as sf_mod
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopoDS import TopoDS

    real_cls = sf_mod.ShapeFix_Shape

    class _ReversingShapeFix(real_cls):  # type: ignore[misc,valid-type]
        def Shape(self) -> Any:
            shp = super().Shape()
            if shp.ShapeType() == TopAbs_SOLID:
                return TopoDS.Solid_s(shp.Reversed())
            return shp

    monkeypatch.setattr(sf_mod, "ShapeFix_Shape", _ReversingShapeFix)
    ents = extract_dxf_3dsolids(FIXTURES_DIR / "standin-box-r2000-sat.dxf")
    model = parse_acis_sat(ents[0].sat_text)
    res = build_occt_shape_from_model(model, name="REVERSED_SINGLE")
    assert res.is_solid and res.is_valid_brep
    vol, _ = _signed_vol_and_centroid(res.shape)
    assert vol > 0.0 and abs(vol - 1000.0) < 1e-3, f"expected +1000.0, got {vol}"


def test_shapefix_shape_reversal_guarded_compound(monkeypatch: pytest.MonkeyPatch) -> None:
    import OCP.ShapeFix as sf_mod
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopoDS import TopoDS

    real_cls = sf_mod.ShapeFix_Shape

    class _ReversingShapeFix(real_cls):  # type: ignore[misc,valid-type]
        def Shape(self) -> Any:
            shp = super().Shape()
            if shp.ShapeType() == TopAbs_SOLID:
                return TopoDS.Solid_s(shp.Reversed())
            return shp

    monkeypatch.setattr(sf_mod, "ShapeFix_Shape", _ReversingShapeFix)
    sat = _SatBuilder().build(
        [
            [
                ("box", (0, 0, 0, 20, 20, 20)),
                ("box", (3, 3, 3, 17, 17, 17)),
            ],
            [
                ("box", (8, 8, 8, 12, 12, 13)),
            ],
        ]
    )
    res = build_occt_shape_from_model(parse_acis_sat(sat), name="REVERSED_COMPOUND")
    assert res.is_solid and res.is_valid_brep
    vols = _solid_signed_volumes(res.shape)
    assert len(vols) == 2
    assert all(v > 0.0 for v in vols), f"expected all positive solids, got {vols}"
    assert abs(sum(vols) - 5336.0) < 1e-3


def test_second_shapefix_shape_disables_fix_solid_mode(monkeypatch: pytest.MonkeyPatch) -> None:
    import OCP.ShapeFix as sf_mod

    real_cls = sf_mod.ShapeFix_Shape
    seen_modes: list[int] = []

    class _SpyShapeFix(real_cls):  # type: ignore[misc,valid-type]
        def Perform(self) -> bool:
            seen_modes.append(int(self.FixSolidMode))
            return super().Perform()

    monkeypatch.setattr(sf_mod, "ShapeFix_Shape", _SpyShapeFix)
    ents = extract_dxf_3dsolids(FIXTURES_DIR / "standin-box-r2000-sat.dxf")
    model = parse_acis_sat(ents[0].sat_text)
    res = build_occt_shape_from_model(model, name="SPY_SOLID_MODE")
    assert res.is_solid and res.is_valid_brep
    assert seen_modes and all(m == 0 for m in seen_modes), f"expected FixSolidMode==0, got {seen_modes}"


def _moebius_band_sat(mirror: bool) -> str:
    """A one-sided band of ten planar triangles: a shell that cannot be oriented."""
    n_seg = 5
    sign = -1.0 if mirror else 1.0
    row_p: list[tuple[float, float, float]] = []
    row_q: list[tuple[float, float, float]] = []
    for i in range(n_seg):
        ang = 2.0 * math.pi * i / n_seg
        half = ang / 2.0
        mid = (10.0 * math.cos(ang), 10.0 * math.sin(ang), 50.0)
        off = (2.0 * math.cos(half) * math.cos(ang), 2.0 * math.cos(half) * math.sin(ang), 2.0 * math.sin(half))
        row_p.append((mid[0] + off[0], sign * (mid[1] + off[1]), mid[2] + off[2]))
        row_q.append((mid[0] - off[0], sign * (mid[1] - off[1]), mid[2] - off[2]))
    triangles: list[tuple[tuple[float, float, float], ...]] = []
    for i in range(n_seg):
        # the last segment joins the first one with the two rows swapped: the half twist
        p_next, q_next = (row_p[i + 1], row_q[i + 1]) if i + 1 < n_seg else (row_q[0], row_p[0])
        triangles.append((row_p[i], row_q[i], p_next))
        triangles.append((row_q[i], q_next, p_next))

    sb = _SatBuilder()
    body_id = sb.add("")
    lump_id = sb.add("")
    shell_id = sb.add("")
    face_ids = [sb.add("") for _ in triangles]
    for k, corners in enumerate(triangles):
        a, b, c = corners
        u = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
        v = (c[0] - a[0], c[1] - a[1], c[2] - a[2])
        nrm = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        len_n = math.sqrt(nrm[0] ** 2 + nrm[1] ** 2 + nrm[2] ** 2)
        len_u = math.sqrt(u[0] ** 2 + u[1] ** 2 + u[2] ** 2)
        surf_id = sb.add(
            f"plane-surface $-1 {a[0]} {a[1]} {a[2]} "
            f"{nrm[0] / len_n} {nrm[1] / len_n} {nrm[2] / len_n} "
            f"{u[0] / len_u} {u[1] / len_u} {u[2] / len_u} forward_v I I I I #"
        )
        v_ids = [sb.add(f"vertex $-1 $-1 ${sb.add(f'point $-1 {x} {y} {z} #')} #") for x, y, z in corners]
        loop_id = sb.add("")
        co_ids = [sb.add("") for _ in range(3)]
        for j in range(3):
            pa, pb = corners[j], corners[(j + 1) % 3]
            d = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2])
            ln = math.sqrt(d[0] ** 2 + d[1] ** 2 + d[2] ** 2)
            cid = sb.add(f"straight-curve $-1 {pa[0]} {pa[1]} {pa[2]} {d[0] / ln} {d[1] / ln} {d[2] / ln} I I #")
            eid = sb.add(f"edge $-1 ${v_ids[j]} 0 ${v_ids[(j + 1) % 3]} {ln} $-1 ${cid} forward @7 unknown #")
            sb.lines[co_ids[j]] = (
                f"coedge $-1 ${co_ids[(j + 1) % 3]} ${co_ids[(j - 1) % 3]} $-1 ${eid} forward ${loop_id} # "
            )
        next_f = face_ids[k + 1] if k + 1 < len(face_ids) else -1
        sb.lines[loop_id] = f"loop $-1 $-1 ${co_ids[0]} ${face_ids[k]} #"
        sb.lines[face_ids[k]] = f"face $-1 ${next_f} ${loop_id} ${shell_id} $-1 ${surf_id} forward single #"
    sb.lines[shell_id] = f"shell $-1 $-1 $-1 ${face_ids[0]} $-1 ${lump_id} #"
    sb.lines[lump_id] = f"lump $-1 $-1 ${shell_id} ${body_id} #"
    sb.lines[body_id] = f"body $-1 ${lump_id} $-1 $-1 #"
    header = [
        "700 0 1 0",
        "10 test-model 10 acis-7.0 24 Sun Dec 20 12:00:00 2026",
        "1 9.9999999999999995e-07 1e-10",
    ]
    return "\n".join(header + sb.lines + ["End-of-ACIS-data"]) + "\n"


@pytest.mark.parametrize("mirror", [False, True], ids=["band", "mirrored_band"])
def test_shell_that_cannot_be_oriented_is_returned_as_a_shell(mirror: bool) -> None:
    # ShapeFix_Solid cannot make a solid from a one-sided shell and hands back a
    # shell. Its signed volume is arbitrary, and so is the sign: the band and its
    # mirror image give opposite signs, and both must come back as an open shell.
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    res = build_occt_shape_from_model(parse_acis_sat(_moebius_band_sat(mirror)), "MOEBIUS_BAND", "3DSOLID")

    assert res.shape is not None
    assert not res.is_solid
    assert not TopExp_Explorer(res.shape, TopAbs_SOLID).More()
    n_faces = 0
    exp = TopExp_Explorer(res.shape, TopAbs_FACE)
    while exp.More():
        n_faces += 1
        exp.Next()
    assert n_faces == 10
