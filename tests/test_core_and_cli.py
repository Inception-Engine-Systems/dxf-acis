# SPDX-License-Identifier: LGPL-2.1-or-later
"""Comprehensive pytest suite for dxf-acis core library, 23 real fixtures, exporters, and CLI."""

from __future__ import annotations

import hashlib
import json
import math
import os
import struct
import subprocess
import sys
from pathlib import Path

import dxf_acis
from dxf_acis import (
    AcisRecord,
    compute_mesh_diagnostics,
    dxf_to_acis_meshes,
    encode_dxf_acis_sat_lines,
    export_glb,
    export_obj,
    export_stl,
    extract_dxf_3dsolids,
    extract_dxf_inserts,
    load_acis_models,
    merge_meshes,
    parse_acis_sat,
    serialize_acis_sab,
    tessellate_acis_model,
)
from dxf_acis.mesh import AcisHeader

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures"


class SatBuilder:
    """Builds deterministic ACIS v700 SAT records for synthetic CAD stress fixtures."""

    def __init__(self, units_mm: float = 1.0) -> None:
        self.units_mm = units_mm
        self.lines: list[str] = []
        self.records: dict[int, AcisRecord] = {}

    def _add(self, etype: str, toks: list[object], line_str: str) -> int:
        idx = len(self.lines)
        self.lines.append(line_str)
        self.records[idx] = AcisRecord(index=idx, entity_type=etype, tokens=list(toks))
        return idx

    def point(self, x: float, y: float, z: float) -> int:
        return self._add("point", [("ref", -1), x, y, z], f"point $-1 {x:.8g} {y:.8g} {z:.8g} #")

    def vertex(self, pt_idx: int) -> int:
        return self._add("vertex", [("ref", -1), ("ref", -1), ("ref", pt_idx)], f"vertex $-1 $-1 ${pt_idx} #")

    def straight(self, rx: float, ry: float, rz: float, dx: float, dy: float, dz: float) -> int:
        return self._add(
            "straight-curve",
            [("ref", -1), rx, ry, rz, dx, dy, dz],
            f"straight-curve $-1 {rx:.8g} {ry:.8g} {rz:.8g} {dx:.8g} {dy:.8g} {dz:.8g} #",
        )

    def ellipse(
        self,
        cx: float,
        cy: float,
        cz: float,
        nx: float,
        ny: float,
        nz: float,
        mx: float,
        my: float,
        mz: float,
        ratio: float = 1.0,
    ) -> int:
        return self._add(
            "ellipse-curve",
            [("ref", -1), cx, cy, cz, nx, ny, nz, mx, my, mz, ratio],
            (
                f"ellipse-curve $-1 {cx:.8g} {cy:.8g} {cz:.8g} {nx:.8g} {ny:.8g} {nz:.8g} "
                f"{mx:.8g} {my:.8g} {mz:.8g} {ratio:.8g} #"
            ),
        )

    def plane(self, rx: float, ry: float, rz: float, nx: float, ny: float, nz: float) -> int:
        return self._add(
            "plane-surface",
            [("ref", -1), rx, ry, rz, nx, ny, nz, 1.0, 0.0, 0.0, "forward_v"],
            f"plane-surface $-1 {rx:.8g} {ry:.8g} {rz:.8g} {nx:.8g} {ny:.8g} {nz:.8g} 1 0 0 forward_v #",
        )

    def cone(
        self,
        rx: float,
        ry: float,
        rz: float,
        ax: float,
        ay: float,
        az: float,
        mx: float,
        my: float,
        mz: float,
        ratio: float,
        sin_a: float,
        cos_a: float,
    ) -> int:
        return self._add(
            "cone-surface",
            [("ref", -1), rx, ry, rz, ax, ay, az, mx, my, mz, ratio, sin_a, cos_a],
            (
                f"cone-surface $-1 {rx:.8g} {ry:.8g} {rz:.8g} {ax:.8g} {ay:.8g} {az:.8g} "
                f"{mx:.8g} {my:.8g} {mz:.8g} {ratio:.8g} {sin_a:.8g} {cos_a:.8g} #"
            ),
        )

    def sphere(self, cx: float, cy: float, cz: float, rad: float) -> int:
        return self._add(
            "sphere-surface",
            [("ref", -1), cx, cy, cz, rad, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            f"sphere-surface $-1 {cx:.8g} {cy:.8g} {cz:.8g} {rad:.8g} 1 0 0 0 0 1 #",
        )

    def torus(
        self,
        cx: float,
        cy: float,
        cz: float,
        nx: float,
        ny: float,
        nz: float,
        r_maj: float,
        r_min: float,
    ) -> int:
        return self._add(
            "torus-surface",
            [("ref", -1), cx, cy, cz, nx, ny, nz, r_maj, r_min, 1.0, 0.0, 0.0],
            f"torus-surface $-1 {cx:.8g} {cy:.8g} {cz:.8g} {nx:.8g} {ny:.8g} {nz:.8g} {r_maj:.8g} {r_min:.8g} 1 0 0 #",
        )

    def spline(self) -> int:
        return self._add("spline-surface", [("ref", -1), "rational", 3, 3], "spline-surface $-1 rational 3 3 #")

    def edge(
        self,
        v0: int,
        v1: int,
        curve_id: int,
        t0: float = 0.0,
        t1: float = 1.0,
        sense: str = "forward",
    ) -> int:
        return self._add(
            "edge",
            [("ref", -1), ("ref", v0), t0, ("ref", v1), t1, ("ref", -1), ("ref", curve_id), sense],
            f"edge $-1 ${v0} {t0:.8g} ${v1} {t1:.8g} $-1 ${curve_id} {sense} #",
        )

    def transform(
        self,
        r0: tuple[float, float, float],
        r1: tuple[float, float, float],
        r2: tuple[float, float, float],
        trans: tuple[float, float, float],
        scale: float = 1.0,
        reflect: bool = False,
    ) -> int:
        rflag = "reflect" if reflect else "no_reflect"
        toks: list[object] = [
            ("ref", -1),
            r0[0],
            r0[1],
            r0[2],
            r1[0],
            r1[1],
            r1[2],
            r2[0],
            r2[1],
            r2[2],
            trans[0],
            trans[1],
            trans[2],
            scale,
            "rotate",
            rflag,
            "no_shear",
        ]
        s = (
            f"transform $-1 {r0[0]:.8g} {r0[1]:.8g} {r0[2]:.8g} "
            f"{r1[0]:.8g} {r1[1]:.8g} {r1[2]:.8g} "
            f"{r2[0]:.8g} {r2[1]:.8g} {r2[2]:.8g} "
            f"{trans[0]:.8g} {trans[1]:.8g} {trans[2]:.8g} {scale:.8g} rotate {rflag} no_shear #"
        )
        return self._add("transform", toks, s)

    def build_extruded_prism(
        self,
        profile_xy: list[tuple[float, float]],
        z0: float,
        z1: float,
        tref: int = -1,
    ) -> int:
        n = len(profile_xy)
        bot_v = [self.vertex(self.point(x, y, z0)) for x, y in profile_xy]
        top_v = [self.vertex(self.point(x, y, z1)) for x, y in profile_xy]

        bot_e = []
        top_e = []
        side_e = []
        for i in range(n):
            ni = (i + 1) % n
            x0, y0 = profile_xy[i]
            x1, y1 = profile_xy[ni]
            bot_e.append(self.edge(bot_v[i], bot_v[ni], self.straight(x0, y0, z0, x1 - x0, y1 - y0, 0.0)))
            top_e.append(self.edge(top_v[i], top_v[ni], self.straight(x0, y0, z1, x1 - x0, y1 - y0, 0.0)))
            side_e.append(self.edge(bot_v[i], top_v[i], self.straight(x0, y0, z0, 0.0, 0.0, z1 - z0)))

        face_specs: list[tuple[int, str, list[list[tuple[int, str]]]]] = []
        bot_loop = [(bot_e[(n - 1 - i)], "reversed") for i in range(n)]
        face_specs.append((self.plane(0.0, 0.0, z0, 0.0, 0.0, -1.0), "forward", [bot_loop]))
        top_loop = [(top_e[i], "forward") for i in range(n)]
        face_specs.append((self.plane(0.0, 0.0, z1, 0.0, 0.0, 1.0), "forward", [top_loop]))
        for i in range(n):
            ni = (i + 1) % n
            x0, y0 = profile_xy[i]
            x1, y1 = profile_xy[ni]
            dx, dy = x1 - x0, y1 - y0
            ln = math.hypot(dx, dy)
            nx, ny = dy / ln, -dx / ln
            s_id = self.plane(x0, y0, z0, nx, ny, 0.0)
            face_specs.append(
                (
                    s_id,
                    "forward",
                    [[(bot_e[i], "forward"), (side_e[ni], "forward"), (top_e[i], "reversed"), (side_e[i], "reversed")]],
                )
            )

        return self.assemble_body([(face_specs, tref)])[0]

    def _reserve_records(self, count: int) -> int:
        start = len(self.lines)
        for idx in range(start, start + count):
            self.lines.append("")
            self.records[idx] = AcisRecord(index=idx, entity_type="placeholder", tokens=[])
        return start

    def _set_record(self, idx: int, etype: str, toks: list[object], line_str: str) -> None:
        self.lines[idx] = line_str
        self.records[idx] = AcisRecord(index=idx, entity_type=etype, tokens=list(toks))

    def assemble_body(
        self, lumps_spec: list[tuple[list[tuple[int, str, list[list[tuple[int, str]]]]], int]]
    ) -> list[int]:
        body_ids: list[int] = []
        for shell_faces_spec, tref in lumps_spec:
            b_id = self._reserve_records(1)
            l_id = self._reserve_records(1)
            s_id = self._reserve_records(1)
            body_ids.append(b_id)
            self._set_record(
                b_id,
                "body",
                [("ref", -1), ("ref", l_id), ("ref", -1), ("ref", tref)],
                f"body $-1 ${l_id} $-1 ${tref} #",
            )
            self._set_record(
                l_id,
                "lump",
                [("ref", -1), ("ref", -1), ("ref", s_id), ("ref", b_id)],
                f"lump $-1 $-1 ${s_id} ${b_id} #",
            )

            f_ids = [self._reserve_records(1) for _ in shell_faces_spec]
            self._set_record(
                s_id,
                "shell",
                [("ref", -1), ("ref", -1), ("ref", -1), ("ref", f_ids[0]), ("ref", -1), ("ref", l_id)],
                f"shell $-1 $-1 $-1 ${f_ids[0]} $-1 ${l_id} #",
            )

            for f_idx, (surf_id, fsense, loops_co_spec) in enumerate(shell_faces_spec):
                fid = f_ids[f_idx]
                next_fid = f_ids[f_idx + 1] if f_idx + 1 < len(f_ids) else -1
                if not loops_co_spec:
                    self._set_record(
                        fid,
                        "face",
                        [
                            ("ref", -1),
                            ("ref", next_fid),
                            ("ref", -1),
                            ("ref", s_id),
                            ("ref", -1),
                            ("ref", surf_id),
                            fsense,
                            "single",
                        ],
                        f"face $-1 ${next_fid} $-1 ${s_id} $-1 ${surf_id} {fsense} single #",
                    )
                    continue

                lp_ids = [self._reserve_records(1) for _ in loops_co_spec]
                self._set_record(
                    fid,
                    "face",
                    [
                        ("ref", -1),
                        ("ref", next_fid),
                        ("ref", lp_ids[0]),
                        ("ref", s_id),
                        ("ref", -1),
                        ("ref", surf_id),
                        fsense,
                        "single",
                    ],
                    f"face $-1 ${next_fid} ${lp_ids[0]} ${s_id} $-1 ${surf_id} {fsense} single #",
                )
                for l_idx, co_list in enumerate(loops_co_spec):
                    lid = lp_ids[l_idx]
                    next_lid = lp_ids[l_idx + 1] if l_idx + 1 < len(lp_ids) else -1
                    co_ids = [self._reserve_records(1) for _ in co_list]
                    self._set_record(
                        lid,
                        "loop",
                        [("ref", -1), ("ref", next_lid), ("ref", co_ids[0]), ("ref", fid)],
                        f"loop $-1 ${next_lid} ${co_ids[0]} ${fid} #",
                    )
                    nco = len(co_ids)
                    for c_i, (eid, csense) in enumerate(co_list):
                        cid = co_ids[c_i]
                        nxt_c = co_ids[(c_i + 1) % nco]
                        prv_c = co_ids[(c_i - 1) % nco]
                        self._set_record(
                            cid,
                            "coedge",
                            [
                                ("ref", -1),
                                ("ref", nxt_c),
                                ("ref", prv_c),
                                ("ref", -1),
                                ("ref", eid),
                                csense,
                                ("ref", lid),
                                ("ref", -1),
                            ],
                            f"coedge $-1 ${nxt_c} ${prv_c} $-1 ${eid} {csense} ${lid} $-1 #",
                        )
        return body_ids

    def to_header(self) -> AcisHeader:
        return AcisHeader(
            version=700,
            num_records=len(self.lines),
            num_entities=len(self.lines),
            has_history=0,
            product_id="ACIS_CleanRoom",
            acis_version="ACIS 7.0 NT",
            date_str="Sat Nov 21 12:30:00 2026",
            units_scale_mm=self.units_mm,
            resabs=1e-6,
            resnor=1e-10,
        )

    def to_sat_text(self) -> str:
        h = self.to_header()
        h1 = f"{h.version} {h.num_records} {h.num_entities} {h.has_history}"
        h2 = f"@{len(h.product_id)} {h.product_id} @{len(h.acis_version)} {h.acis_version} @{len(h.date_str)} {h.date_str}"
        h3 = f"{h.units_scale_mm:g} {h.resabs:g} {h.resnor:g}"
        return "\n".join([h1, h2, h3] + self.lines + ["End-of-ACIS-data"])

    def to_sab_bytes(self) -> bytes:
        return serialize_acis_sab(self.to_header(), self.records)


def _wrap_dxf_sat(sat_text: str, handle: str = "A1", version: str = "AC1018") -> str:
    pairs = [
        (0, "SECTION"),
        (2, "HEADER"),
        (9, "$ACADVER"),
        (1, version),
        (0, "ENDSEC"),
        (0, "SECTION"),
        (2, "ENTITIES"),
    ]
    pairs.extend([(0, "3DSOLID"), (5, handle), (8, "0"), (70, "1")])
    pairs.extend(encode_dxf_acis_sat_lines(sat_text))
    pairs.extend([(0, "ENDSEC"), (0, "EOF")])
    return "\n".join(f"{c}\n{v}" for c, v in pairs) + "\n"


def _wrap_dxf_sab(sab_bytes: bytes, handle: str = "B1", version: str = "AC1027") -> str:
    pairs = [
        (0, "SECTION"),
        (2, "HEADER"),
        (9, "$ACADVER"),
        (1, version),
        (0, "ENDSEC"),
        (0, "SECTION"),
        (2, "ENTITIES"),
    ]
    pairs.extend([(0, "3DSOLID"), (5, handle), (8, "0"), (70, "1")])
    hex_str = sab_bytes.hex().upper()
    for i in range(0, len(hex_str), 254):
        pairs.append((310, hex_str[i : i + 254]))
    pairs.extend([(0, "ENDSEC"), (0, "EOF")])
    return "\n".join(f"{c}\n{v}" for c, v in pairs) + "\n"


def _build_synthetic_fixtures() -> dict[str, tuple[str, int]]:
    out: dict[str, tuple[str, int]] = {}

    # 1. Structural Wide-Flange I-Beam (12-vertex non-convex polygon, 240mm long)
    b1 = SatBuilder()
    ibeam_xy = [
        (-40.0, -50.0),
        (40.0, -50.0),
        (40.0, -38.0),
        (6.0, -38.0),
        (6.0, 38.0),
        (40.0, 38.0),
        (40.0, 50.0),
        (-40.0, 50.0),
        (-40.0, 38.0),
        (-6.0, 38.0),
        (-6.0, -38.0),
        (-40.0, -38.0),
    ]
    b1.build_extruded_prism(ibeam_xy, 0.0, 240.0)
    out["01_structural_ibeam_sat"] = (_wrap_dxf_sat(b1.to_sat_text(), "F101"), 2)

    # 2. Bolted Mounting Plate (160x100x20mm) with 2 cylindrical through-holes (genus=2 -> chi=-2)
    b2 = SatBuilder()
    plate_xy = [(-80.0, -50.0), (80.0, -50.0), (80.0, 50.0), (-80.0, 50.0)]
    z0, z1 = 0.0, 20.0
    pv_b = [b2.vertex(b2.point(x, y, z0)) for x, y in plate_xy]
    pv_t = [b2.vertex(b2.point(x, y, z1)) for x, y in plate_xy]
    pe_b = [
        b2.edge(
            pv_b[i],
            pv_b[(i + 1) % 4],
            b2.straight(
                plate_xy[i][0],
                plate_xy[i][1],
                z0,
                plate_xy[(i + 1) % 4][0] - plate_xy[i][0],
                plate_xy[(i + 1) % 4][1] - plate_xy[i][1],
                0.0,
            ),
        )
        for i in range(4)
    ]
    pe_t = [
        b2.edge(
            pv_t[i],
            pv_t[(i + 1) % 4],
            b2.straight(
                plate_xy[i][0],
                plate_xy[i][1],
                z1,
                plate_xy[(i + 1) % 4][0] - plate_xy[i][0],
                plate_xy[(i + 1) % 4][1] - plate_xy[i][1],
                0.0,
            ),
        )
        for i in range(4)
    ]
    pe_s = [
        b2.edge(pv_b[i], pv_t[i], b2.straight(plate_xy[i][0], plate_xy[i][1], z0, 0.0, 0.0, z1 - z0)) for i in range(4)
    ]

    hole_faces = []
    bot_hole_loops = []
    top_hole_loops = []
    for hx, hr in ((-42.0, 18.0), (42.0, 18.0)):
        vb = b2.vertex(b2.point(hx + hr, 0.0, z0))
        vt = b2.vertex(b2.point(hx + hr, 0.0, z1))
        eb = b2.edge(vb, vb, b2.ellipse(hx, 0.0, z0, 0.0, 0.0, 1.0, hr, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi)
        et = b2.edge(vt, vt, b2.ellipse(hx, 0.0, z1, 0.0, 0.0, 1.0, hr, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi)
        bot_hole_loops.append([(eb, "forward")])
        top_hole_loops.append([(et, "reversed")])
        csurf = b2.cone(hx, 0.0, z0, 0.0, 0.0, 1.0, hr, 0.0, 0.0, 1.0, 0.0, 1.0)
        hole_faces.append((csurf, "reversed", [[(eb, "forward")], [(et, "forward")]]))

    faces2 = [
        (
            b2.plane(0.0, 0.0, z0, 0.0, 0.0, -1.0),
            "forward",
            [[(pe_b[3 - i], "reversed") for i in range(4)]] + bot_hole_loops,
        ),
        (
            b2.plane(0.0, 0.0, z1, 0.0, 0.0, 1.0),
            "forward",
            [[(pe_t[i], "forward") for i in range(4)]] + top_hole_loops,
        ),
    ]
    for i in range(4):
        ni = (i + 1) % 4
        dx, dy = plate_xy[ni][0] - plate_xy[i][0], plate_xy[ni][1] - plate_xy[i][1]
        ln = math.hypot(dx, dy)
        faces2.append(
            (
                b2.plane(plate_xy[i][0], plate_xy[i][1], z0, dy / ln, -dx / ln, 0.0),
                "forward",
                [[(pe_b[i], "forward"), (pe_s[ni], "forward"), (pe_t[i], "reversed"), (pe_s[i], "reversed")]],
            )
        )
    faces2.extend(hole_faces)
    b2.assemble_body([(faces2, -1)])
    out["02_bolted_mounting_plate_sat"] = (_wrap_dxf_sat(b2.to_sat_text(), "F102"), -2)

    # 3. Stepped Taper Shaft
    b3 = SatBuilder()
    v_z0 = b3.vertex(b3.point(42.0, 0.0, 0.0))
    v_z1_out = b3.vertex(b3.point(42.0, 0.0, 55.0))
    v_z1_in = b3.vertex(b3.point(28.0, 0.0, 55.0))
    v_z2 = b3.vertex(b3.point(14.0, 0.0, 135.0))
    e_z0 = b3.edge(v_z0, v_z0, b3.ellipse(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 42.0, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi)
    e_z1_out = b3.edge(
        v_z1_out, v_z1_out, b3.ellipse(0.0, 0.0, 55.0, 0.0, 0.0, 1.0, 42.0, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi
    )
    e_z1_in = b3.edge(
        v_z1_in, v_z1_in, b3.ellipse(0.0, 0.0, 55.0, 0.0, 0.0, 1.0, 28.0, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi
    )
    e_z2 = b3.edge(v_z2, v_z2, b3.ellipse(0.0, 0.0, 135.0, 0.0, 0.0, 1.0, 14.0, 0.0, 0.0, 1.0), 0.0, 2.0 * math.pi)
    ang = math.atan2(-14.0, 80.0)
    faces3 = [
        (b3.plane(0.0, 0.0, 0.0, 0.0, 0.0, -1.0), "forward", [[(e_z0, "reversed")]]),
        (
            b3.cone(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 42.0, 0.0, 0.0, 1.0, 0.0, 1.0),
            "forward",
            [[(e_z0, "forward")], [(e_z1_out, "forward")]],
        ),
        (b3.plane(0.0, 0.0, 55.0, 0.0, 0.0, 1.0), "forward", [[(e_z1_out, "forward")], [(e_z1_in, "reversed")]]),
        (
            b3.cone(0.0, 0.0, 55.0, 0.0, 0.0, 1.0, 28.0, 0.0, 0.0, 1.0, math.sin(ang), math.cos(ang)),
            "forward",
            [[(e_z1_in, "forward")], [(e_z2, "forward")]],
        ),
        (b3.plane(0.0, 0.0, 135.0, 0.0, 0.0, 1.0), "forward", [[(e_z2, "forward")]]),
    ]
    b3.assemble_body([(faces3, -1)])
    out["03_stepped_taper_shaft_sat"] = (_wrap_dxf_sat(b3.to_sat_text(), "F103"), 2)

    # 4. Binary SAB (R2013+ group 310 hex) Multi-Lump Sphere + Torus
    b4 = SatBuilder()
    b4.assemble_body(
        [
            ([(b4.sphere(0.0, 0.0, 38.0, 38.0), "forward", [])], -1),
            ([(b4.torus(0.0, 0.0, 38.0, 0.0, 1.0, 0.0, 52.0, 12.0), "forward", [])], -1),
        ]
    )
    out["04_ball_and_torus_collar_sab"] = (_wrap_dxf_sab(b4.to_sab_bytes(), "F104"), 2)

    # 5. Transformed Non-Convex L-Bracket (35-deg rotation + negative reflection det < 0)
    b5 = SatBuilder()
    l_xy = [(-45.0, -45.0), (45.0, -45.0), (45.0, -15.0), (-15.0, -15.0), (-15.0, 45.0), (-45.0, 45.0)]
    th = math.radians(35.0)
    t5 = b5.transform(
        (-math.cos(th), -math.sin(th), 0.0),
        (-math.sin(th), math.cos(th), 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 0.0, 0.0),
        1.0,
        reflect=True,
    )
    b5.build_extruded_prism(l_xy, 0.0, 50.0, tref=t5)
    out["05_transformed_l_bracket_sat"] = (_wrap_dxf_sat(b5.to_sat_text(), "F105"), 2)

    # 6. Spline fallback diagnostic test
    b6 = SatBuilder()
    b6.assemble_body([([(b6.spline(), "forward", [])], -1)])
    out["06_spline_fallback_warning_sat"] = (_wrap_dxf_sat(b6.to_sat_text(), "F106"), 0)

    return out


def _bbox(verts: list[tuple[float, float, float]]) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    xs = [v[0] for v in verts]
    ys = [v[1] for v in verts]
    zs = [v[2] for v in verts]
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


def test_package_metadata_and_zero_dep_imports() -> None:
    assert dxf_acis.__version__ == "1.1.0"
    assert hasattr(dxf_acis, "export_stl")
    assert hasattr(dxf_acis, "load_acis_models")
    assert hasattr(dxf_acis, "dxf_to_occt_shapes")
    assert hasattr(dxf_acis, "export_step")


def test_synthetic_stress_fixtures_and_exporters(tmp_path: Path) -> None:
    fixtures = _build_synthetic_fixtures()
    assert len(fixtures) == 6

    exported_meshes = []
    for name, (dxf_text, expected_chi) in fixtures.items():
        dxf_path = tmp_path / f"{name}.dxf"
        dxf_path.write_text(dxf_text, encoding="utf-8")

        results = dxf_to_acis_meshes(dxf_path, angular_segments=32)
        assert len(results) == 1
        res = results[0]

        if name.startswith("06_"):
            assert len(res.warnings) >= 1 and "spline-surface" in res.warnings[0]
            continue

        d = res.diagnostics
        assert d.is_watertight_manifold
        assert d.boundary_edges == 0
        assert d.non_manifold_edges == 0
        assert d.euler_chi == expected_chi
        assert d.face_count > 14
        assert d.signed_volume_mm3 > 0.0
        exported_meshes.append(res)

        # STL export verification
        stl_path = export_stl(res, tmp_path / f"{name}.stl")
        stl_bytes = stl_path.read_bytes()
        assert len(stl_bytes) == 84 + 50 * len(res.faces)
        (tri_count,) = struct.unpack_from("<I", stl_bytes, 80)
        assert tri_count == len(res.faces)
        nxyz_v012 = struct.unpack_from("<12fH", stl_bytes, 84)
        assert all(math.isfinite(x) for x in nxyz_v012[:12])

        # OBJ export verification
        obj_path = export_obj(res, tmp_path / f"{name}.obj")
        obj_lines = obj_path.read_text(encoding="utf-8").splitlines()
        assert sum(1 for ln in obj_lines if ln.startswith("v ")) == len(res.vertices)
        assert sum(1 for ln in obj_lines if ln.startswith("f ")) == len(res.faces)

        # GLB export verification
        glb_path = export_glb(res, tmp_path / f"{name}.glb")
        glb_bytes = glb_path.read_bytes()
        magic, version, total_len = struct.unpack_from("<4sII", glb_bytes, 0)
        assert magic == b"glTF"
        assert version == 2
        assert total_len == len(glb_bytes)
        j_len, j_type = struct.unpack_from("<II", glb_bytes, 12)
        assert j_type == 0x4E4F534A
        gltf_json = json.loads(glb_bytes[20 : 20 + j_len].decode("utf-8"))
        assert gltf_json["asset"]["version"] == "2.0"
        assert gltf_json["accessors"][0]["count"] == len(res.vertices)
        assert gltf_json["accessors"][2]["count"] == len(res.faces) * 3

    combined = merge_meshes(exported_meshes, name="combined_stress")
    assert combined.diagnostics.is_watertight_manifold
    assert combined.diagnostics.boundary_edges == 0
    assert combined.diagnostics.non_manifold_edges == 0
    assert combined.diagnostics.face_count == sum(len(m.faces) for m in exported_meshes)


def test_standalone_sat_and_sab_loading(tmp_path: Path) -> None:
    b = SatBuilder()
    b.build_extruded_prism([(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)], 0.0, 10.0)
    sat_path = tmp_path / "unit_box_10mm.sat"
    sab_path = tmp_path / "unit_box_10mm.sab"
    sat_path.write_text(b.to_sat_text(), encoding="utf-8")
    sab_path.write_bytes(b.to_sab_bytes())

    for fp, expected_fmt in ((sat_path, "sat"), (sab_path, "sab")):
        ents = extract_dxf_3dsolids(fp)
        assert len(ents) == 1
        assert ents[0].format_kind == expected_fmt
        models = load_acis_models(fp)
        assert len(models) == 1
        assert models[0].source_format == expected_fmt
        meshes = dxf_to_acis_meshes(fp)
        assert len(meshes) == 1
        diag = compute_mesh_diagnostics(meshes[0].vertices, meshes[0].faces)
        assert diag.is_watertight_manifold
        assert abs(diag.signed_volume_mm3 - 1000.0) < 1e-6

    parsed = parse_acis_sat(b.to_sat_text())
    assert any(r.entity_type == "body" for r in parsed.records.values())


def test_manifest_lists_all_23_real_fixtures_with_exact_sha256() -> None:
    manifest = json.loads((FIXTURES_DIR / "MANIFEST.json").read_text(encoding="utf-8"))
    entries = manifest["fixtures"]
    assert len(entries) == 23
    for row in entries:
        fp = FIXTURES_DIR / row["filename"]
        assert fp.is_file(), f"Missing fixture {row['filename']}"
        data = fp.read_bytes()
        assert len(data) == row["file_size_bytes"], f"Size mismatch for {row['filename']}"
        assert hashlib.sha256(data).hexdigest() == row["sha256"], f"SHA-256 mismatch for {row['filename']}"


def test_standin_box_r2000_sat_and_r2018_sab() -> None:
    for fname, expected_fmt in (
        ("standin-box-r2000-sat.dxf", "sat"),
        ("standin-box-r2018-sab.dxf", "sab"),
    ):
        fp = FIXTURES_DIR / fname
        meshes = dxf_to_acis_meshes(fp, angular_segments=32)
        assert len(meshes) == 1
        m = meshes[0]
        assert m.source_format == expected_fmt
        assert m.entity_type == "3DSOLID"
        assert m.warnings == []
        d = m.diagnostics
        assert d.is_watertight_manifold
        assert d.boundary_edges == 0
        assert d.non_manifold_edges == 0
        assert d.euler_chi == 2
        assert abs(d.signed_volume_mm3 - 1000.0) < 1e-6
        bmin, bmax = _bbox(m.vertices)
        size = tuple(round(bmax[i] - bmin[i], 6) for i in range(3))
        assert size == (10.0, 10.0, 10.0)


def test_all_13_real_dxf_fixtures(tmp_path: Path) -> None:
    dxf_files = sorted(FIXTURES_DIR.glob("*.dxf"))
    assert len(dxf_files) == 13

    by_name: dict[str, object] = {}
    lines_by_handle: dict[str, object] = {}

    for dxf_path in dxf_files:
        meshes = dxf_to_acis_meshes(dxf_path, angular_segments=32, include_blocks=True)
        assert len(meshes) > 0, f"{dxf_path.name} extracted 0 entities"
        for m in meshes:
            d = m.diagnostics
            assert m.warnings == [], f"Unexpected warnings in {dxf_path.name}:{m.name}: {m.warnings}"
            if m.entity_type == "3DSOLID":
                assert d.is_watertight_manifold, f"{dxf_path.name}:{m.name} not watertight: {d}"
                assert d.boundary_edges == 0
                assert d.non_manifold_edges == 0
                assert d.signed_volume_mm3 > 0.0
            else:
                assert d.face_count > 0
                assert d.non_manifold_edges == 0
            by_name[m.name] = m
            if dxf_path.name == "jscad_acad2017_3Dlines.dxf":
                lines_by_handle[m.handle] = m

    # Quantitative cross-checks
    m99 = by_name["3DSOLID_99"]
    ma5 = by_name["3DSOLID_A5"]
    ma6 = by_name["3DSOLID_A6"]
    assert abs(m99.diagnostics.signed_volume_mm3 - 875.0) < 1e-3
    assert 895.0 < ma5.diagnostics.signed_volume_mm3 < 906.0
    assert ma6.diagnostics.euler_chi == 0 and 895.0 < ma6.diagnostics.signed_volume_mm3 < 915.0

    # AutoCAD 2017 binary NURBS EXTRUDEDSURFACE handle 123
    m123 = lines_by_handle["123"]
    assert m123.diagnostics.face_count >= 40
    assert m123.warnings == []

    # Export check on real multi-solid DXF
    merged = merge_meshes(dxf_to_acis_meshes(FIXTURES_DIR / "ezdxf_3dsolids.dxf"), name="ezdxf_3dsolids")
    stl_out = export_stl(merged, tmp_path / "ezdxf_3dsolids.stl")
    assert stl_out.stat().st_size == 84 + 50 * len(merged.faces)


def test_all_10_real_sat_fixtures() -> None:
    sat_files = sorted(FIXTURES_DIR.glob("*.sat"))
    assert len(sat_files) == 10

    expected_watertight_sats = {
        "ansys_implant_rod.sat",
        "rosetta_extrude.asym.sat",
        "rosetta_hemisphere_tilted.sat",
        "rosetta_shell_dome.sat",
        "rosetta_solid.cone.asym.sat",
        "rosetta_wall_door_window.sat",
    }

    # One entity per ACIS body, as AutoCAD's ACISIN makes them; every other file has a single body.
    expected_bodies = {
        "rosetta_nurbs.from_conversion.extrude.sat": 7,
        "rosetta_wall_door_window.sat": 7,
        "tbc_revit_solid.sat": 3,
    }

    vols: dict[str, float] = {}
    for sat_path in sat_files:
        loaded = load_acis_models(sat_path)
        assert len(loaded) == expected_bodies.get(sat_path.name, 1)
        segs = 32 if sat_path.name == "ansys_implant_rod.sat" else 24
        vols[sat_path.name] = 0.0
        for k, lm in enumerate(loaded):
            m = tessellate_acis_model(lm.model, name=lm.name, angular_segments=segs, entity_type=lm.entity_type)
            d = m.diagnostics
            assert d.face_count > 0
            assert d.non_manifold_edges == 0
            assert m.warnings == []
            if sat_path.name == "rosetta_nurbs_rational.sat":
                assert lm.entity_type == "SURFACE"
                assert d.is_open_sheet
            if sat_path.name in expected_watertight_sats and lm.entity_type == "3DSOLID":
                assert d.is_watertight_manifold, f"{lm.name} expected watertight manifold"
                assert d.signed_volume_mm3 > 0.0
            if k == 0 or lm.entity_type == "3DSOLID":
                vols[sat_path.name] += d.signed_volume_mm3

    assert abs(vols["rosetta_wall_door_window.sat"] - 2020913370.80) < 1.0
    assert abs(vols["rosetta_nurbs.from_conversion.extrude.sat"] - 6056.078125) < 1e-6


def test_dxf_insert_block_resolution() -> None:
    dxf_p = FIXTURES_DIR / "ezdxf_uncommon.dxf"
    meshes = dxf_to_acis_meshes(dxf_p, angular_segments=24, include_blocks=False, resolve_inserts=True)
    assert len(meshes) >= 1
    assert all(m.diagnostics.is_watertight_manifold for m in meshes)


def _run_cli(args: list[str]) -> subprocess.CompletedProcess[str]:
    env = dict(os.environ)
    src_dir = str(REPO_ROOT / "src")
    env["PYTHONPATH"] = f"{src_dir}:{env['PYTHONPATH']}" if env.get("PYTHONPATH") else src_dir
    return subprocess.run(
        [sys.executable, "-m", "dxf_acis.cli", *args],
        cwd=str(REPO_ROOT),
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )


def test_cli_inspect_convert_and_verify(tmp_path: Path) -> None:
    box_sab = FIXTURES_DIR / "standin-box-r2018-sab.dxf"
    rod_sat = FIXTURES_DIR / "ansys_implant_rod.sat"

    # inspect --json on DXF and SAT
    p_ins = _run_cli(["inspect", str(box_sab), "--json", "--include-blocks", "--resolve-inserts"])
    assert p_ins.returncode == 0, p_ins.stderr
    ins_data = json.loads(p_ins.stdout)
    assert ins_data["entity_count"] == 1
    assert abs(ins_data["entities"][0]["signed_volume_mm3"] - 1000.0) < 1e-4
    assert ins_data["entities"][0]["size_mm"] == [10.0, 10.0, 10.0]

    p_ins_sat = _run_cli(["inspect", str(rod_sat), "--json"])
    assert p_ins_sat.returncode == 0, p_ins_sat.stderr
    assert json.loads(p_ins_sat.stdout)["entities"][0]["is_watertight_manifold"] is True

    # convert to STL, OBJ, GLB
    for ext in ("stl", "obj", "glb"):
        out_p = tmp_path / f"box.{ext}"
        p_conv = _run_cli(
            [
                "convert",
                str(box_sab),
                "-o",
                str(out_p),
                "--format",
                ext,
                "--segments",
                "24",
                "--include-blocks",
                "--resolve-inserts",
            ]
        )
        assert p_conv.returncode == 0, p_conv.stderr
        assert out_p.is_file() and out_p.stat().st_size > 0

    # verify --json
    p_ver = _run_cli(["verify", str(box_sab), "--json"])
    assert p_ver.returncode == 0, p_ver.stderr
    ver_data = json.loads(p_ver.stdout)
    assert ver_data["passed"] is True

    # verify failure on empty DXF & missing file
    empty_dxf = tmp_path / "empty.dxf"
    empty_dxf.write_text("0\nSECTION\n2\nENTITIES\n0\nENDSEC\n0\nEOF\n", encoding="utf-8")
    p_empty = _run_cli(["verify", str(empty_dxf), "--json"])
    assert p_empty.returncode == 1

    p_missing = _run_cli(["inspect", str(tmp_path / "missing.dxf")])
    assert p_missing.returncode == 2
    p_missing = _run_cli(["inspect", str(tmp_path / "missing.dxf")])
    assert p_missing.returncode == 2


def test_dxf_text_with_unicode_line_separators_keeps_group_pairs(tmp_path: Path) -> None:
    """A text value may hold U+0085, U+2028 or a form feed; only CR/LF end a DXF line.

    str.splitlines() also breaks at those characters, which shifts every group pair after the text by one line:
    all 3DSOLIDs that follow it were dropped without a message.
    """
    src = (FIXTURES_DIR / "ezdxf_3dsolids.dxf").read_text(encoding="utf-8")
    expected = [(e.handle, len(e.sat_text)) for e in extract_dxf_3dsolids(src)]
    assert len(expected) == 5
    marker = "ENTITIES\n"
    assert src.count(marker) == 1
    for sep in ("\u0085", "\u2028", "\u2029", "\x0b", "\x0c", "\x1c", "\x1d", "\x1e"):
        note = f"  0\nTEXT\n  5\nFFF0\n  8\n0\n 10\n0.0\n 20\n0.0\n 40\n1.0\n  1\nline one{sep}line two\n"
        dxf_p = tmp_path / "separator.dxf"
        dxf_p.write_text(src.replace(marker, marker + note), encoding="utf-8", newline="")
        got = [(e.handle, len(e.sat_text)) for e in extract_dxf_3dsolids(dxf_p)]
        assert got == expected, f"U+{ord(sep):04X}"
        assert len(extract_dxf_inserts(dxf_p)) == len(extract_dxf_inserts(src))
