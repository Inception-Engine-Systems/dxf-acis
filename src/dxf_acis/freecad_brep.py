# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Native FreeCAD Part (OpenCASCADE) B-Rep importer for ACIS (.sat / .sab / .dxf).

Rebuilds smooth parametric OpenCASCADE Part.Shape / Part.Solid objects directly
using FreeCAD's built-in FreeCAD and Part modules without requiring cadquery-ocp.
"""

from __future__ import annotations

import contextlib
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .mesh import (
    AcisModel,
    AcisRecord,
    DxfInsertPlacement,
    _extract_transform,
    _face_is_double_sided,
    _find_ref_by_type,
    _is_coedge_type,
    _is_edge_type,
    _is_ref,
    _is_vertex_type,
    _payload_floats_and_vecs,
    _payload_refs,
    _plane_basis,
    _sense_is_forward,
    _strip_entity_header,
    _v_add,
    _v_cross,
    _v_dot,
    _v_len,
    _v_norm,
    _v_scale,
    _v_sub,
    dxf_to_acis_meshes,
    load_acis_models,
    tessellate_acis_model,
)
from .nurbs import (
    build_acis_subtype_table,
    eval_bspline_curve,
    parse_acis_bspline_curve,
    parse_acis_bspline_surface,
)


@dataclass
class FreeCADShapeResult:
    name: str
    entity_type: str
    source_format: str
    shape: Any
    is_solid: bool
    is_valid_brep: bool
    face_count: int
    volume_mm3: float
    used_mesh_fallback: bool
    warnings: list[str]


def _fc_vec(p: tuple[float, float, float]) -> Any:
    import FreeCAD

    return FreeCAD.Vector(float(p[0]), float(p[1]), float(p[2]))


def _fc_norm_vec(v: tuple[float, float, float]) -> Any:
    return _fc_vec(_v_norm(v))


def _apply_freecad_matrix(shape: Any, mat_tuple: tuple[Any, Any, Any], trans: Any, scale: float, umm: float) -> Any:
    import FreeCAD

    r0, r1, r2 = mat_tuple
    s = scale * umm
    is_id = (
        abs(r0[0] * s - 1.0) < 1e-12
        and abs(r1[1] * s - 1.0) < 1e-12
        and abs(r2[2] * s - 1.0) < 1e-12
        and abs(r0[1]) + abs(r0[2]) + abs(r1[0]) + abs(r1[2]) + abs(r2[0]) + abs(r2[1]) < 1e-12
        and abs(trans[0]) + abs(trans[1]) + abs(trans[2]) < 1e-12
    )
    if is_id:
        return shape

    m = FreeCAD.Matrix(
        r0[0] * s,
        r1[0] * s,
        r2[0] * s,
        trans[0] * umm,
        r0[1] * s,
        r1[1] * s,
        r2[1] * s,
        trans[1] * umm,
        r0[2] * s,
        r1[2] * s,
        r2[2] * s,
        trans[2] * umm,
        0.0,
        0.0,
        0.0,
        1.0,
    )
    det = _v_dot(r0, _v_cross(r1, r2))
    if abs(det - 1.0) < 1e-6 and abs(s - 1.0) < 1e-9:
        out = shape.copy()
        out.transformShape(m, False, False)
        return out
    out = shape.transformGeometry(m)
    if out.Solids and out.Volume < 0.0:
        out.reverse()
    return out


def _apply_freecad_insert_placement(shape: Any, ins: DxfInsertPlacement) -> Any:
    import FreeCAD

    rad = math.radians(ins.rotation_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    sx, sy, sz = ins.scale
    tx, ty, tz = ins.position
    is_identity = (
        abs(sx - 1.0) < 1e-12
        and abs(sy - 1.0) < 1e-12
        and abs(sz - 1.0) < 1e-12
        and abs(rad) < 1e-12
        and abs(tx) < 1e-12
        and abs(ty) < 1e-12
        and abs(tz) < 1e-12
    )
    if is_identity:
        return shape

    m = FreeCAD.Matrix(
        sx * ca,
        -sy * sa,
        0.0,
        tx,
        sx * sa,
        sy * ca,
        0.0,
        ty,
        0.0,
        0.0,
        sz,
        tz,
        0.0,
        0.0,
        0.0,
        1.0,
    )
    if abs(sx - 1.0) < 1e-9 and abs(sy - 1.0) < 1e-9 and abs(sz - 1.0) < 1e-9:
        out = shape.copy()
        out.transformShape(m, False, False)
        return out
    out = shape.transformGeometry(m)
    if out.Solids and out.Volume < 0.0:
        out.reverse()
    return out


def build_freecad_shape_from_model(
    model: AcisModel,
    name: str = "ACIS_Solid",
    entity_type: str = "3DSOLID",
    apply_header_units: bool = True,
) -> FreeCADShapeResult:
    """Reconstruct a smooth native FreeCAD Part.Shape/Part.Solid from an AcisModel."""
    import FreeCAD  # noqa: F401
    import Part

    warnings: list[str] = []
    # ACIS header unit -> mm. AutoCAD ignores this unit for DXF 3DSOLIDs (coordinates are drawing units),
    # so callers that need DXF-consistent coordinates pass apply_header_units=False.
    units_mm = float(model.header.units_scale_mm or 1.0) if apply_header_units else 1.0
    subtype_table = build_acis_subtype_table(model.records)

    def _matches_type(et: str, expected_type: str) -> bool:
        if expected_type == "coedge":
            return _is_coedge_type(et)
        if expected_type == "edge":
            return _is_edge_type(et)
        if expected_type == "vertex":
            return _is_vertex_type(et)
        return et == expected_type

    def _walk_linked(start_id: int | None, expected_type: str) -> list[int]:
        out: list[int] = []
        seen: set[int] = set()
        cur = start_id
        while cur is not None and cur >= 0 and cur in model.records and cur not in seen:
            seen.add(cur)
            rec = model.records[cur]
            if not _matches_type(rec.entity_type, expected_type):
                break
            out.append(cur)
            prefs = _payload_refs(rec)
            nxt = prefs[0] if prefs else -1
            if nxt >= 0 and nxt in model.records and _matches_type(model.records[nxt].entity_type, expected_type):
                cur = nxt
            else:
                cur = None
        return out

    def _get_point(v_rec_id: int) -> tuple[float, float, float]:
        vrec = model.records[v_rec_id]
        pt_ref = _find_ref_by_type(model, vrec, "point")
        if pt_ref is None:
            raise ValueError(f"Vertex ${v_rec_id} missing point ref")
        coords = _payload_floats_and_vecs(model.records[pt_ref])
        return (coords[0], coords[1], coords[2])

    def _parse_edge_info(erec: AcisRecord) -> tuple[int | None, int | None, float | None, float | None]:
        payload = _strip_entity_header(erec)
        v_refs: list[tuple[int, int]] = []
        for idx_i, tok in enumerate(payload):
            if _is_ref(tok):
                rid = tok[1]
                if rid >= 0 and rid in model.records and _is_vertex_type(model.records[rid].entity_type):
                    v_refs.append((idx_i, rid))
                    if len(v_refs) == 2:
                        break
        if len(v_refs) < 2:
            if len(v_refs) == 1:
                return v_refs[0][1], v_refs[0][1], None, None
            return None, None, None, None
        i0, v0 = v_refs[0]
        i1, v1 = v_refs[1]
        t0 = None
        if i0 + 1 < i1 and isinstance(payload[i0 + 1], (int, float)) and not isinstance(payload[i0 + 1], bool):
            t0 = float(payload[i0 + 1])
        t1 = None
        if (
            i1 + 1 < len(payload)
            and isinstance(payload[i1 + 1], (int, float))
            and not isinstance(payload[i1 + 1], bool)
        ):
            t1 = float(payload[i1 + 1])
        return v0, v1, t0, t1

    def _make_freecad_edge(edge_id: int, reverse: bool) -> Any | None:
        erec = model.records[edge_id]
        v0, v1, t0_raw, t1_raw = _parse_edge_info(erec)
        if v0 is None or v1 is None:
            return None
        curve_ref = None
        for r in _payload_refs(erec):
            if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-curve"):
                curve_ref = r
                break
        if curve_ref is None:
            return None

        p0 = _get_point(v0)
        p1 = _get_point(v1)
        crec = model.records[curve_ref]
        ctype = crec.entity_type

        if ctype == "straight-curve":
            if _v_len(_v_sub(p1, p0)) < 1e-9:
                return None
            edge = Part.LineSegment(_fc_vec(p0), _fc_vec(p1)).toShape()
            if reverse:
                edge = edge.reversed()
            return edge

        if ctype == "ellipse-curve":
            nums = _payload_floats_and_vecs(crec)
            if len(nums) < 10:
                return None
            center = (nums[0], nums[1], nums[2])
            normal = _v_norm((nums[3], nums[4], nums[5]))
            major = (nums[6], nums[7], nums[8])
            ratio = abs(float(nums[9]))
            r_maj = _v_len(major)
            r_min = r_maj * ratio
            minor = _v_scale(_v_cross(normal, major), ratio)

            if abs(ratio - 1.0) <= 1e-6:
                gcurve = Part.Circle(_fc_vec(center), _fc_norm_vec(normal), r_maj)
                proj = _v_scale(normal, _v_dot(major, normal))
                x_ortho = _v_sub(major, proj)
                if _v_len(x_ortho) > 1e-12:
                    gcurve.XAxis = _fc_norm_vec(x_ortho)
                flip_minor = False
            elif r_maj >= r_min:
                s1 = _v_add(center, major)
                s2 = _v_add(center, minor)
                gcurve = Part.Ellipse(_fc_vec(s1), _fc_vec(s2), _fc_vec(center))
                flip_minor = False
            else:
                s1 = _v_add(center, minor)
                s2 = _v_add(center, major)
                gcurve = Part.Ellipse(_fc_vec(s1), _fc_vec(s2), _fc_vec(center))
                flip_minor = True

            def _eval(ang: float) -> tuple[float, float, float]:
                return _v_add(center, _v_add(_v_scale(major, math.cos(ang)), _v_scale(minor, math.sin(ang))))

            edge_fwd = _sense_is_forward(erec, True)
            if v0 == v1:
                edge = gcurve.toShape()
                if not edge_fwd:
                    edge = edge.reversed()
                if reverse:
                    edge = edge.reversed()
                return edge

            if t0_raw is not None and t1_raw is not None and abs(t1_raw - t0_raw) > 1e-9:
                d_fwd = _v_len(_v_sub(_eval(t0_raw), p0)) + _v_len(_v_sub(_eval(t1_raw), p1))
                d_rev = _v_len(_v_sub(_eval(t1_raw), p0)) + _v_len(_v_sub(_eval(t0_raw), p1))
                u_start, u_end = (t0_raw, t1_raw) if d_fwd <= d_rev else (t1_raw, t0_raw)
            else:
                u_dir = _v_scale(major, 1.0 / max(r_maj, 1e-12))
                v_dir = _v_scale(minor, 1.0 / max(r_min, 1e-12))
                u_start = math.atan2(_v_dot(_v_sub(p0, center), v_dir), _v_dot(_v_sub(p0, center), u_dir))
                u_end = math.atan2(_v_dot(_v_sub(p1, center), v_dir), _v_dot(_v_sub(p1, center), u_dir))
                if edge_fwd and u_end <= u_start:
                    u_end += 2.0 * math.pi
                elif not edge_fwd and u_end >= u_start:
                    u_end -= 2.0 * math.pi

            if flip_minor:
                u_start -= 0.5 * math.pi
                u_end -= 0.5 * math.pi

            if u_end >= u_start:
                edge = gcurve.toShape(u_start, u_end)
            else:
                edge = gcurve.toShape(u_end, u_start).reversed()
            if reverse:
                edge = edge.reversed()
            return edge

        if ctype == "intcurve-curve":
            bsc = parse_acis_bspline_curve(crec.tokens, subtype_table)
            if bsc is not None:
                bc = Part.BSplineCurve()
                poles = [_fc_vec(pt) for pt in bsc.poles]
                if bsc.rational:
                    bc.buildFromPolesMultsKnots(
                        poles,
                        bsc.occt_mults,
                        bsc.distinct_knots,
                        False,
                        bsc.degree,
                        [float(wv) for wv in bsc.weights],
                    )
                else:
                    bc.buildFromPolesMultsKnots(
                        poles,
                        bsc.occt_mults,
                        bsc.distinct_knots,
                        False,
                        bsc.degree,
                    )

                edge_fwd = _sense_is_forward(erec, True)
                if v0 == v1:
                    edge = bc.toShape()
                    if not edge_fwd:
                        edge = edge.reversed()
                    if reverse:
                        edge = edge.reversed()
                    return edge

                if (
                    t0_raw is not None
                    and t1_raw is not None
                    and abs(t1_raw - t0_raw) > 1e-9
                    and t0_raw >= bsc.u_min - 1e-4
                    and t1_raw <= bsc.u_max + 1e-4
                ):
                    t0_c = min(max(t0_raw, bsc.u_min), bsc.u_max)
                    t1_c = min(max(t1_raw, bsc.u_min), bsc.u_max)
                    p0_eval = eval_bspline_curve(bsc, t0_c)
                    p1_eval = eval_bspline_curve(bsc, t1_c)
                    d_fwd = _v_len(_v_sub(p0_eval, p0)) + _v_len(_v_sub(p1_eval, p1))
                    d_rev = _v_len(_v_sub(p1_eval, p0)) + _v_len(_v_sub(p0_eval, p1))
                    u_start, u_end = (t0_c, t1_c) if d_fwd <= d_rev else (t1_c, t0_c)
                else:
                    u_start, u_end = (bsc.u_min, bsc.u_max) if edge_fwd else (bsc.u_max, bsc.u_min)

                if abs(u_end - u_start) < 1e-9:
                    u_start, u_end = bsc.u_min, bsc.u_max
                if u_end >= u_start:
                    edge = bc.toShape(u_start, u_end)
                else:
                    edge = bc.toShape(u_end, u_start).reversed()
                if reverse:
                    edge = edge.reversed()
                return edge

        warnings.append(f"FreeCAD Part: unsupported curve '{ctype}' on edge ${edge_id}.")
        return None

    def _build_wires(face_id: int) -> tuple[list[Any], list[tuple[float, float, float]]]:
        frec = model.records[face_id]
        loop_ids = _walk_linked(_find_ref_by_type(model, frec, "loop"), "loop")
        wires: list[Any] = []
        apex_pts: list[tuple[float, float, float]] = []
        for lid in loop_ids:
            lrec = model.records[lid]
            co_ids = _walk_linked(_find_ref_by_type(model, lrec, "coedge"), "coedge")
            edges: list[Any] = []
            for cid in co_ids:
                crec = model.records[cid]
                eid = _find_ref_by_type(model, crec, "edge")
                if eid is None:
                    continue
                co_fwd = _sense_is_forward(crec, True)
                fe = _make_freecad_edge(eid, reverse=(not co_fwd))
                if fe is None:
                    v0, v1, _, _ = _parse_edge_info(model.records[eid])
                    if v0 is not None and v0 == v1:
                        apex_pts.append(_get_point(v0))
                    continue
                edges.append(fe)
            if edges:
                try:
                    w = Part.Wire(edges)
                except (Part.OCCError, RuntimeError, ValueError):
                    sorted_edges = Part.__sortEdges__(edges)
                    w = Part.Wire(sorted_edges)
                if not w.isNull() and w.isClosed():
                    wires.append(w)
        return wires, apex_pts

    def _wire_diag_sq(w: Any) -> float:
        bb = w.BoundBox
        return bb.XLength * bb.XLength + bb.YLength * bb.YLength + bb.ZLength * bb.ZLength

    def _make_trimmed_face(gsurf: Any, wires_list: list[Any]) -> Any | None:
        wires_sorted = sorted(wires_list, key=_wire_diag_sq, reverse=True) if len(wires_list) > 1 else wires_list
        for outer_w in (wires_sorted[0], wires_sorted[0].reversed()):
            try:
                candidate = Part.Face(gsurf, outer_w)
                if len(wires_sorted) > 1:
                    candidate.cutHoles(wires_sorted[1:])
                candidate.validate()
                if not candidate.isNull() and candidate.isValid():
                    return candidate
                candidate.fix(1e-3, 1e-5, 1.0)
                if not candidate.isNull() and candidate.isValid():
                    return candidate
            except (Part.OCCError, RuntimeError, ValueError):
                continue
        return None

    def _build_shell_shape(shell_ids: list[int], mat: Any, trans: Any, scale: float) -> Any | None:
        face_ids: list[int] = []
        for sid in shell_ids:
            srec = model.records[sid]
            face_ids.extend(_walk_linked(_find_ref_by_type(model, srec, "face"), "face"))
        if not face_ids:
            return None

        if len(face_ids) == 1:
            frec = model.records[face_ids[0]]
            surf_id = next(
                (
                    r
                    for r in _payload_refs(frec)
                    if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-surface")
                ),
                None,
            )
            wires, _ = _build_wires(face_ids[0])
            if surf_id is not None and not wires:
                s_rec = model.records[surf_id]
                nums = _payload_floats_and_vecs(s_rec)
                if s_rec.entity_type == "sphere-surface" and len(nums) >= 4:
                    shp = Part.makeSphere(abs(nums[3]), _fc_vec((nums[0], nums[1], nums[2])))
                    return _apply_freecad_matrix(shp, mat, trans, scale, units_mm)
                if s_rec.entity_type == "torus-surface" and len(nums) >= 8:
                    shp = Part.makeTorus(
                        abs(nums[6]),
                        abs(nums[7]),
                        _fc_vec((nums[0], nums[1], nums[2])),
                        _fc_norm_vec((nums[3], nums[4], nums[5])),
                    )
                    return _apply_freecad_matrix(shp, mat, trans, scale, units_mm)

        built_faces: list[Any] = []
        is_double = False

        for fid in face_ids:
            frec = model.records[fid]
            if _face_is_double_sided(frec):
                is_double = True
            surf_id = next(
                (
                    r
                    for r in _payload_refs(frec)
                    if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-surface")
                ),
                None,
            )
            if surf_id is None:
                continue
            s_rec = model.records[surf_id]
            stype = s_rec.entity_type
            wires, apex_pts = _build_wires(fid)
            nums = _payload_floats_and_vecs(s_rec)

            gsurf: Any = None
            if stype == "plane-surface" and len(nums) >= 6:
                gsurf = Part.Plane(_fc_vec((nums[0], nums[1], nums[2])), _fc_norm_vec((nums[3], nums[4], nums[5])))
            elif stype == "cone-surface" and len(nums) >= 12:
                root = (nums[0], nums[1], nums[2])
                axis = _v_norm((nums[3], nums[4], nums[5]))
                major = (nums[6], nums[7], nums[8])
                ratio = float(nums[9]) if abs(nums[9]) > 1e-12 else 1.0
                sin_a = float(nums[10])
                cos_a = float(nums[11])
                r_maj = _v_len(major)

                if len(wires) == 2:
                    try:
                        loft = Part.makeLoft([wires[0], wires[1]], False, True)
                        if loft.Faces:
                            built_faces.extend(loft.Faces)
                            continue
                    except (Part.OCCError, RuntimeError, ValueError) as exc:
                        warnings.append(f"FreeCAD Part: 2-wire cone loft fallback on face ${fid}: {exc}")

                if abs(ratio - 1.0) > 1e-5:
                    warnings.append(f"FreeCAD Part: elliptical cone-surface on face ${fid} skipped.")
                    continue
                if abs(sin_a) < 1e-8:
                    gsurf = Part.Cylinder()
                    gsurf.Center = _fc_vec(root)
                    gsurf.Axis = _fc_vec(axis)
                    gsurf.Radius = r_maj
                else:
                    if apex_pts and len(wires) == 1:
                        try:
                            loft = Part.makeLoft([wires[0], Part.Vertex(_fc_vec(apex_pts[0]))], False, True)
                            if loft.Faces:
                                built_faces.extend(loft.Faces)
                                continue
                        except (Part.OCCError, RuntimeError, ValueError) as exc:
                            warnings.append(f"FreeCAD Part: apex cone loft fallback on face ${fid}: {exc}")
                    semi_angle = math.atan2(sin_a, abs(cos_a))
                    ax_dir = axis if sin_a > 0.0 else _v_scale(axis, -1.0)
                    gsurf = Part.Cone()
                    gsurf.Center = _fc_vec(root)
                    gsurf.Axis = _fc_vec(ax_dir)
                    gsurf.Radius = r_maj
                    gsurf.SemiAngle = abs(semi_angle)
            elif stype == "torus-surface" and len(nums) >= 8:
                center = (nums[0], nums[1], nums[2])
                normal = _v_norm((nums[3], nums[4], nums[5]))
                if len(wires) == 2:
                    u_ax, v_ax, _ = _plane_basis(normal)
                    bb0 = wires[0].BoundBox.Center
                    bb1 = wires[1].BoundBox.Center
                    c0 = _v_sub((bb0.x, bb0.y, bb0.z), center)
                    c1 = _v_sub((bb1.x, bb1.y, bb1.z), center)
                    u0 = math.atan2(_v_dot(c0, v_ax), _v_dot(c0, u_ax))
                    u1 = math.atan2(_v_dot(c1, v_ax), _v_dot(c1, u_ax))
                    du = u1 - u0
                    while du > math.pi:
                        du -= 2.0 * math.pi
                    while du <= -math.pi:
                        du += 2.0 * math.pi
                    rev_dir = normal if du >= 0.0 else _v_scale(normal, -1.0)
                    try:
                        rev = wires[0].revolve(_fc_vec(center), _fc_vec(rev_dir), math.degrees(abs(du)))
                        if rev.Faces:
                            built_faces.extend(rev.Faces)
                            continue
                    except (Part.OCCError, RuntimeError, ValueError) as exc:
                        warnings.append(f"FreeCAD Part: torus revolve fallback on face ${fid}: {exc}")
                gsurf = Part.Toroid()
                gsurf.Center = _fc_vec(center)
                gsurf.Axis = _fc_vec(normal)
                gsurf.MajorRadius = abs(nums[6])
                gsurf.MinorRadius = abs(nums[7])
            elif stype == "sphere-surface" and len(nums) >= 4:
                gsurf = Part.Sphere()
                gsurf.Center = _fc_vec((nums[0], nums[1], nums[2]))
                gsurf.Radius = abs(nums[3])
            elif stype == "spline-surface":
                bss = parse_acis_bspline_surface(s_rec.tokens, subtype_table)
                if bss is None:
                    warnings.append(f"FreeCAD Part: spline-surface ${surf_id} missing bs3_surface.")
                    continue
                nv = len(bss.poles)
                nu = len(bss.poles[0])
                poles_uv = [[_fc_vec(bss.poles[iv][iu]) for iv in range(nv)] for iu in range(nu)]
                gsurf = Part.BSplineSurface()
                if bss.rational:
                    weights_uv = [[float(bss.weights[iv][iu]) for iv in range(nv)] for iu in range(nu)]
                    gsurf.buildFromPolesMultsKnots(
                        poles_uv,
                        bss.u_occt_mults,
                        bss.v_occt_mults,
                        bss.u_distinct,
                        bss.v_distinct,
                        False,
                        False,
                        bss.u_degree,
                        bss.v_degree,
                        weights_uv,
                    )
                else:
                    gsurf.buildFromPolesMultsKnots(
                        poles_uv,
                        bss.u_occt_mults,
                        bss.v_occt_mults,
                        bss.u_distinct,
                        bss.v_distinct,
                        False,
                        False,
                        bss.u_degree,
                        bss.v_degree,
                    )
            else:
                warnings.append(f"FreeCAD Part: unsupported surface '{stype}' on face ${fid}.")
                continue

            if gsurf is None or not wires:
                continue

            face = _make_trimmed_face(gsurf, wires)
            if (face is None or face.isNull()) and stype == "spline-surface":
                with contextlib.suppress(Part.OCCError, RuntimeError, ValueError):
                    face = Part.Face(gsurf)

            if face is None or face.isNull():
                warnings.append(f"FreeCAD Part: Face construction failed on face ${fid} ({stype}).")
                continue

            built_faces.append(face)

        if not built_faces:
            return None

        tol_candidates = [5e-2] if len(shell_ids) > 1 else [1e-3, 5e-2]
        sewed = Part.makeCompound(built_faces)
        for tol in tol_candidates:
            cand = Part.makeCompound(built_faces)
            with contextlib.suppress(Part.OCCError, RuntimeError, ValueError):
                cand.sewShape(tol)
            sewed = cand
            if cand.Shells:
                break

        result_shape = sewed
        if not is_double and entity_type == "3DSOLID" and sewed.Shells:
            if len(sewed.Shells) == 1:
                try:
                    solid = Part.makeSolid(sewed.Shells[0])
                    if solid.Volume < 0.0:
                        solid.reverse()
                    if not solid.isNull() and solid.isValid() and len(solid.Faces) == len(sewed.Faces):
                        result_shape = solid
                except (Part.OCCError, RuntimeError, ValueError):
                    result_shape = sewed
            else:
                solids = []
                for sh in sewed.Shells:
                    try:
                        sol = Part.makeSolid(sh)
                        if sol.Volume < 0.0:
                            sol.reverse()
                        if not sol.isNull() and sol.isValid():
                            solids.append(sol)
                    except (Part.OCCError, RuntimeError, ValueError):
                        pass
                if solids and sum(len(s.Faces) for s in solids) == len(sewed.Faces):
                    result_shape = solids[0] if len(solids) == 1 else Part.makeCompound(solids)

        return _apply_freecad_matrix(result_shape, mat, trans, scale, units_mm)

    built_shapes: list[Any] = []
    body_ids = [idx for idx, r in sorted(model.records.items()) if r.entity_type == "body"]
    for bid in body_ids:
        brec = model.records[bid]
        tref = _find_ref_by_type(model, brec, "transform")
        mat, trans, scale, _ = _extract_transform(model, tref)
        lump_head = _find_ref_by_type(model, brec, "lump")
        body_shells: list[int] = []
        for lid in _walk_linked(lump_head, "lump"):
            shell_head = _find_ref_by_type(model, model.records[lid], "shell")
            body_shells.extend(_walk_linked(shell_head, "shell"))
        all_single_face = len(body_shells) > 1 and all(
            len(_walk_linked(_find_ref_by_type(model, model.records[sid], "face"), "face")) == 1 for sid in body_shells
        )
        if all_single_face:
            sh = _build_shell_shape(body_shells, mat, trans, scale)
            if sh is not None:
                built_shapes.append(sh)
        else:
            for sid in body_shells:
                sh = _build_shell_shape([sid], mat, trans, scale)
                if sh is not None:
                    built_shapes.append(sh)

    if not built_shapes:
        return FreeCADShapeResult(
            name=name,
            entity_type=entity_type,
            source_format=model.source_format,
            shape=None,
            is_solid=False,
            is_valid_brep=False,
            face_count=0,
            volume_mm3=0.0,
            used_mesh_fallback=False,
            warnings=warnings,
        )

    final_shape = built_shapes[0] if len(built_shapes) == 1 else Part.makeCompound(built_shapes)
    f_cnt = len(final_shape.Faces)
    has_solid = len(final_shape.Solids) > 0
    valid = bool(final_shape.isValid())
    vol = abs(float(final_shape.Volume)) if has_solid else 0.0

    return FreeCADShapeResult(
        name=name,
        entity_type=entity_type,
        source_format=model.source_format,
        shape=final_shape,
        is_solid=has_solid,
        is_valid_brep=valid,
        face_count=f_cnt,
        volume_mm3=vol,
        used_mesh_fallback=False,
        warnings=warnings,
    )


def _add_mesh_feature(
    doc: Any,
    name: str,
    vertices: list[tuple[float, float, float]],
    faces: list[tuple[int, int, int]],
) -> Any:
    import FreeCAD  # noqa: F401
    import Mesh

    tri_pts = [[vertices[i0], vertices[i1], vertices[i2]] for i0, i1, i2 in faces]
    mesh_obj = Mesh.Mesh(tri_pts)
    feat = doc.addObject("Mesh::Feature", name)
    feat.Mesh = mesh_obj
    return feat


def import_acis_file_into_freecad(
    doc: Any,
    filepath: str | Path,
    mode: str = "brep",
    include_blocks: bool = True,
    resolve_inserts: bool = True,
    angular_segments: int = 32,
) -> list[Any]:
    """Import ACIS geometry from a .dxf, .sat, or .sab file into a FreeCAD document.

    Modes:
    - "brep": Create native smooth Part::Feature solids/surfaces; fall back to
      Mesh::Feature only if B-Rep reconstruction yields invalid or empty geometry.
    - "mesh": Create watertight Mesh::Feature objects via dxf_acis.mesh.
    - "both": Create both native Part::Feature and Mesh::Feature objects.
    """
    eff_mode = mode.lower().strip()
    if eff_mode not in ("brep", "mesh", "both"):
        raise ValueError(f"Unsupported mode '{mode}' (expected 'brep', 'mesh', or 'both').")

    path = Path(filepath)
    created: list[Any] = []

    if eff_mode in ("mesh", "both"):
        meshes = dxf_to_acis_meshes(
            path,
            angular_segments=angular_segments,
            include_blocks=include_blocks,
            resolve_inserts=resolve_inserts,
        )
        for m in meshes:
            if not m.faces:
                continue
            mname = f"{m.name}_Mesh" if eff_mode == "both" else m.name
            created.append(_add_mesh_feature(doc, mname, m.vertices, m.faces))
        if eff_mode == "mesh":
            return created

    loaded = load_acis_models(path, include_blocks=include_blocks, resolve_inserts=resolve_inserts)
    cached_by_model: dict[int, FreeCADShapeResult] = {}

    for lm in loaded:
        mkey = id(lm.model)
        if mkey not in cached_by_model:
            cached_by_model[mkey] = build_freecad_shape_from_model(
                lm.model,
                name=lm.name,
                entity_type=lm.entity_type,
            )
        base_res = cached_by_model[mkey]
        shape = base_res.shape
        if shape is not None and lm.insert_placement is not None:
            shape = _apply_freecad_insert_placement(shape, lm.insert_placement)

        brep_ok = shape is not None and not shape.isNull() and shape.isValid() and len(shape.Faces) > 0
        if brep_ok:
            feat = doc.addObject("Part::Feature", lm.name)
            feat.Shape = shape
            created.append(feat)
        elif eff_mode == "brep":
            mres = tessellate_acis_model(
                lm.model,
                name=lm.name,
                angular_segments=angular_segments,
                entity_type=lm.entity_type,
                section=lm.section,
                handle=lm.handle,
            )
            if mres.faces:
                created.append(_add_mesh_feature(doc, lm.name, mres.vertices, mres.faces))

    return created
