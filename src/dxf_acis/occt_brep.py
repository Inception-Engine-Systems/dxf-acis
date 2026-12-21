# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Clean-room ACIS (.sat / .sab from DXF) to exact analytic OpenCASCADE (OCCT / FreeCAD Part) B-Rep builder.

Reconstructs exact parametric analytic OpenCASCADE TopoDS_Solid / TopoDS_Shape objects
(Geom_Plane, Geom_CylindricalSurface, Geom_ConicalSurface, Geom_SphericalSurface,
Geom_ToroidalSurface, Geom_Line, Geom_Circle, Geom_Ellipse) directly from AcisModel records
and validates every solid with OpenCASCADE's BRepCheck_Analyzer.

Runs inside any Python environment with OCP (cadquery-ocp) or FreeCAD Part (same OCCT kernel).
"""

from __future__ import annotations

import json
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
    _resolve_vertex_positions,
    _sense_is_forward,
    _strip_entity_header,
    _v_add,
    _v_cross,
    _v_dot,
    _v_len,
    _v_norm,
    _v_scale,
    _v_sub,
    extract_dxf_3dsolids,
    load_acis_models,
    parse_acis_sab,
    parse_acis_sat,
)
from .nurbs import (
    _detect_linear_v_extrusion,
    build_acis_subtype_table,
    eval_bspline_curve,
    extract_skinsur_linear_ellipse,
    parse_acis_bspline_curve,
    parse_acis_bspline_surface,
)


@dataclass
class OCCTSolidResult:
    name: str
    entity_type: str
    source_format: str
    shape: Any
    is_solid: bool
    is_valid_brep: bool
    face_count: int
    exact_volume_mm3: float
    warnings: list[str]


def _gp_pnt(p: tuple[float, float, float]) -> Any:
    from OCP.gp import gp_Pnt

    return gp_Pnt(float(p[0]), float(p[1]), float(p[2]))


def _gp_dir(v: tuple[float, float, float]) -> Any:
    from OCP.gp import gp_Dir

    nv = _v_norm(v)
    return gp_Dir(float(nv[0]), float(nv[1]), float(nv[2]))


def _gp_ax2(
    origin: tuple[float, float, float],
    z_dir: tuple[float, float, float],
    x_dir: tuple[float, float, float] | None = None,
) -> Any:
    from OCP.gp import gp_Ax2

    nz = _v_norm(z_dir)
    if x_dir is not None and _v_len(x_dir) > 1e-12:
        # Orthogonalize x_dir against nz
        proj = _v_scale(nz, _v_dot(x_dir, nz))
        xo = _v_sub(x_dir, proj)
        if _v_len(xo) > 1e-12:
            return gp_Ax2(_gp_pnt(origin), _gp_dir(nz), _gp_dir(xo))
    u, _, _ = _plane_basis(nz)
    return gp_Ax2(_gp_pnt(origin), _gp_dir(nz), _gp_dir(u))


def _gp_ax3(
    origin: tuple[float, float, float],
    z_dir: tuple[float, float, float],
    x_dir: tuple[float, float, float] | None = None,
) -> Any:
    from OCP.gp import gp_Ax3

    ax2 = _gp_ax2(origin, z_dir, x_dir)
    return gp_Ax3(ax2)


def build_occt_shape_from_model(
    model: AcisModel,
    name: str = "ACIS_OCCT_Solid",
    entity_type: str = "3DSOLID",
    apply_header_units: bool = True,
) -> OCCTSolidResult:
    """Reconstruct an exact analytic OpenCASCADE TopoDS_Solid/TopoDS_Shape from an AcisModel."""
    from OCP.BRep import BRep_Builder
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepBuilderAPI import (
        BRepBuilderAPI_GTransform,
        BRepBuilderAPI_MakeEdge,
        BRepBuilderAPI_MakeFace,
        BRepBuilderAPI_MakeSolid,
        BRepBuilderAPI_MakeWire,
        BRepBuilderAPI_Sewing,
        BRepBuilderAPI_Transform,
    )
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere, BRepPrimAPI_MakeTorus
    from OCP.Geom import (
        Geom_BSplineCurve,
        Geom_BSplineSurface,
        Geom_Circle,
        Geom_ConicalSurface,
        Geom_CylindricalSurface,
        Geom_Ellipse,
        Geom_Plane,
        Geom_SphericalSurface,
        Geom_ToroidalSurface,
    )
    from OCP.GeomAbs import GeomAbs_Sphere
    from OCP.gp import gp_Circ, gp_Elips, gp_GTrsf, gp_Trsf
    from OCP.GProp import GProp_GProps
    from OCP.ShapeFix import ShapeFix_Face, ShapeFix_Shape, ShapeFix_Solid
    from OCP.TColgp import TColgp_Array1OfPnt, TColgp_Array2OfPnt
    from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal, TColStd_Array2OfReal
    from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_COMPSOLID, TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS, TopoDS_Compound, TopoDS_Iterator

    warnings: list[str] = []
    # ACIS header unit -> mm. AutoCAD ignores this unit for DXF 3DSOLIDs (coordinates are drawing units),
    # so callers that need DXF-consistent coordinates pass apply_header_units=False.
    units_mm = float(model.header.units_scale_mm or 1.0) if apply_header_units else 1.0
    subtype_table = build_acis_subtype_table(model.records)
    resolved_pts = _resolve_vertex_positions(model, subtype_table)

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
            cur = (
                nxt
                if (nxt >= 0 and nxt in model.records and _matches_type(model.records[nxt].entity_type, expected_type))
                else None
            )
        return out

    def _get_point(v_rec_id: int) -> tuple[float, float, float]:
        if v_rec_id in resolved_pts:
            return resolved_pts[v_rec_id]
        vrec = model.records[v_rec_id]
        pt_ref = _find_ref_by_type(model, vrec, "point")
        assert pt_ref is not None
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
        t0 = (
            float(payload[i0 + 1])
            if (i0 + 1 < i1 and isinstance(payload[i0 + 1], (int, float)) and not isinstance(payload[i0 + 1], bool))
            else None
        )
        t1 = (
            float(payload[i1 + 1])
            if (
                i1 + 1 < len(payload)
                and isinstance(payload[i1 + 1], (int, float))
                and not isinstance(payload[i1 + 1], bool)
            )
            else None
        )
        return v0, v1, t0, t1

    def _make_occt_edge(edge_id: int, reverse: bool) -> Any | None:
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
            return None  # Degenerate apex edge (handled implicitly on cone surface)

        p0 = _get_point(v0)
        p1 = _get_point(v1)
        crec = model.records[curve_ref]
        ctype = crec.entity_type

        if ctype == "straight-curve":
            if _v_len(_v_sub(p1, p0)) < 1e-9:
                return None
            edge = BRepBuilderAPI_MakeEdge(_gp_pnt(p0), _gp_pnt(p1)).Edge()
            if reverse:
                edge.Reverse()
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
                ax2 = _gp_ax2(center, normal, major)
                gcurve = Geom_Circle(gp_Circ(ax2, r_maj))
                flip_minor = False
            elif r_maj >= r_min:
                ax2 = _gp_ax2(center, normal, major)
                gcurve = Geom_Ellipse(gp_Elips(ax2, r_maj, r_min))
                flip_minor = False
            else:
                ax2 = _gp_ax2(center, normal, minor)
                gcurve = Geom_Ellipse(gp_Elips(ax2, r_min, r_maj))
                flip_minor = True

            def _eval(ang: float) -> tuple[float, float, float]:
                return _v_add(center, _v_add(_v_scale(major, math.cos(ang)), _v_scale(minor, math.sin(ang))))

            edge_fwd = _sense_is_forward(erec, True)
            if v0 == v1:
                edge = BRepBuilderAPI_MakeEdge(gcurve).Edge()
                if not edge_fwd:
                    edge.Reverse()
                if reverse:
                    edge.Reverse()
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
                edge = BRepBuilderAPI_MakeEdge(gcurve, u_start, u_end).Edge()
            else:
                edge = BRepBuilderAPI_MakeEdge(gcurve, u_end, u_start).Edge()
                edge.Reverse()
            if reverse:
                edge.Reverse()
            return edge

        if ctype == "intcurve-curve":
            bsc = parse_acis_bspline_curve(crec.tokens, subtype_table)
            if bsc is not None:
                n_p = len(bsc.poles)
                arr_p = TColgp_Array1OfPnt(1, n_p)
                for i_p, pt in enumerate(bsc.poles, 1):
                    arr_p.SetValue(i_p, _gp_pnt(pt))
                n_k = len(bsc.distinct_knots)
                arr_k = TColStd_Array1OfReal(1, n_k)
                arr_m = TColStd_Array1OfInteger(1, n_k)
                for i_k, (kv, mv) in enumerate(zip(bsc.distinct_knots, bsc.occt_mults), 1):
                    arr_k.SetValue(i_k, float(kv))
                    arr_m.SetValue(i_k, int(mv))
                if bsc.rational:
                    arr_w = TColStd_Array1OfReal(1, n_p)
                    for i_p, wv in enumerate(bsc.weights, 1):
                        arr_w.SetValue(i_p, float(wv))
                    gcurve = Geom_BSplineCurve(arr_p, arr_w, arr_k, arr_m, bsc.degree, False)
                else:
                    gcurve = Geom_BSplineCurve(arr_p, arr_k, arr_m, bsc.degree, False)

                edge_fwd = _sense_is_forward(erec, True)
                if v0 == v1:
                    edge = BRepBuilderAPI_MakeEdge(gcurve).Edge()
                    if not edge_fwd:
                        edge.Reverse()
                    if reverse:
                        edge.Reverse()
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
                    d_fwd = _v_len(_v_sub(eval_bspline_curve(bsc, t0_c), p0)) + _v_len(
                        _v_sub(eval_bspline_curve(bsc, t1_c), p1)
                    )
                    d_rev = _v_len(_v_sub(eval_bspline_curve(bsc, t1_c), p0)) + _v_len(
                        _v_sub(eval_bspline_curve(bsc, t0_c), p1)
                    )
                    u_start, u_end = (t0_c, t1_c) if d_fwd <= d_rev else (t1_c, t0_c)
                else:
                    u_start, u_end = (bsc.u_min, bsc.u_max) if edge_fwd else (bsc.u_max, bsc.u_min)

                if abs(u_end - u_start) < 1e-9:
                    u_start, u_end = bsc.u_min, bsc.u_max
                if u_end >= u_start:
                    edge = BRepBuilderAPI_MakeEdge(gcurve, u_start, u_end).Edge()
                else:
                    edge = BRepBuilderAPI_MakeEdge(gcurve, u_end, u_start).Edge()
                    edge.Reverse()
                if reverse:
                    edge.Reverse()
                return edge

        warnings.append(f"OCCT: unsupported curve '{ctype}' on edge ${edge_id}.")
        return None

    def _acis_tolerance(rec: AcisRecord) -> float:
        """Tolerance stored on an ACIS tolerant edge or vertex (tedge/tvertex): its last real token. 0 otherwise."""
        if not rec.entity_type.startswith(("tedge", "tvertex")):
            return 0.0
        for tok in reversed(rec.tokens):
            if isinstance(tok, float):
                return abs(tok)
        return 0.0

    def _loop_tolerance(coedge_ids: list[int]) -> float:
        tol = 0.0
        for cid in coedge_ids:
            eid = _find_ref_by_type(model, model.records[cid], "edge")
            if eid is None:
                continue
            erec = model.records[eid]
            tol = max(tol, _acis_tolerance(erec))
            for vid in _parse_edge_info(erec)[:2]:
                if vid is not None:
                    tol = max(tol, _acis_tolerance(model.records[vid]))
        return tol

    def _connect_tolerant_wire(edges: Any, tol: float) -> Any | None:
        """Join edges whose ends miss each other by up to `tol` (ACIS tolerant topology) into one closed wire."""
        from OCP.ShapeAnalysis import ShapeAnalysis_FreeBounds
        from OCP.ShapeFix import ShapeFix_Wire
        from OCP.TopTools import TopTools_HSequenceOfShape

        seq = TopTools_HSequenceOfShape()
        for edge in edges:
            seq.Append(edge)
        joined = TopTools_HSequenceOfShape()
        ShapeAnalysis_FreeBounds.ConnectEdgesToWires_s(seq, tol, False, joined)
        if joined.Length() != 1:
            return None
        fix = ShapeFix_Wire()
        fix.Load(TopoDS.Wire_s(joined.Value(1)))
        fix.SetPrecision(tol)
        fix.SetMaxTolerance(tol)
        fix.FixConnected(tol)
        fix.FixClosed(tol)
        return fix.Wire()

    def _build_wires(face_id: int) -> tuple[list[Any], list[tuple[float, float, float]]]:
        from OCP.TopTools import TopTools_ListOfShape

        frec = model.records[face_id]
        loop_ids = _walk_linked(_find_ref_by_type(model, frec, "loop"), "loop")
        wires: list[Any] = []
        apex_pts: list[tuple[float, float, float]] = []
        for lid in loop_ids:
            lrec = model.records[lid]
            co_ids = _walk_linked(_find_ref_by_type(model, lrec, "coedge"), "coedge")
            wb = BRepBuilderAPI_MakeWire()
            elist = TopTools_ListOfShape()
            n_edges = 0
            for cid in co_ids:
                crec = model.records[cid]
                eid = _find_ref_by_type(model, crec, "edge")
                if eid is None:
                    continue
                co_fwd = _sense_is_forward(crec, True)
                oe = _make_occt_edge(eid, reverse=(not co_fwd))
                if oe is None:
                    v0, v1, _, _ = _parse_edge_info(model.records[eid])
                    if v0 is not None and v0 == v1:
                        apex_pts.append(_get_point(v0))
                    continue
                elist.Append(oe)
                n_edges += 1
            if n_edges > 0:
                wb.Add(elist)
                if wb.IsDone():
                    wires.append(wb.Wire())
                    continue
                # ACIS tolerant edges/vertices (tedge/tvertex) let curve ends miss their vertices by up to a stored
                # tolerance; the strict wire builder rejects such a loop and the face used to be dropped silently.
                tol = _loop_tolerance(co_ids)
                tolerant_wire = _connect_tolerant_wire(elist, 2.0 * tol) if tol > 0.0 else None
                if tolerant_wire is not None:
                    wires.append(tolerant_wire)
                    warnings.append(f"OCCT: loop ${lid} on face ${face_id} joined within ACIS tolerance {tol:.3g}.")
                else:
                    warnings.append(f"OCCT: could not close loop ${lid} on face ${face_id}.")
        return wires, apex_pts

    def _collect_shell_faces(shell_id: int) -> list[int]:
        srec = model.records[shell_id]
        face_ids: list[int] = []
        seen_faces: set[int] = set()

        def _add_face_chain(head: int | None) -> None:
            for fid in _walk_linked(head, "face"):
                if fid not in seen_faces:
                    seen_faces.add(fid)
                    face_ids.append(fid)

        _add_face_chain(_find_ref_by_type(model, srec, "face"))

        seen_sub: set[int] = set()
        sub_stack: list[int] = []
        sub_head = _find_ref_by_type(model, srec, "subshell")
        if sub_head is not None:
            sub_stack.append(sub_head)
        while sub_stack:
            sub_id = sub_stack.pop()
            if sub_id < 0 or sub_id in seen_sub or sub_id not in model.records:
                continue
            seen_sub.add(sub_id)
            sub_rec = model.records[sub_id]
            if sub_rec.entity_type != "subshell":
                continue
            _add_face_chain(_find_ref_by_type(model, sub_rec, "face"))
            for r in _payload_refs(sub_rec):
                if r >= 0 and r not in seen_sub and r in model.records and model.records[r].entity_type == "subshell":
                    sub_stack.append(r)

        return face_ids

    def _signed_volume(shape: Any) -> float:
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props)
        return float(props.Mass())

    def _reversed_shape(shape: Any) -> Any:
        # ShapeFix_Solid hands back a shell when it cannot make a solid (an open
        # shell that cannot be oriented), so only a real solid is downcast.
        rev = shape.Reversed()
        return TopoDS.Solid_s(rev) if rev.ShapeType() == TopAbs_SOLID else rev

    def _ensure_positive_solid_orientation(shape: Any) -> Any:
        stype = shape.ShapeType()
        if stype == TopAbs_SOLID:
            if _signed_volume(shape) < 0.0:
                return TopoDS.Solid_s(shape.Reversed())
            return shape
        if stype in (TopAbs_COMPOUND, TopAbs_COMPSOLID):
            subs: list[Any] = []
            changed = False
            it = TopoDS_Iterator(shape)
            while it.More():
                sub = it.Value()
                fixed_sub = _ensure_positive_solid_orientation(sub)
                if fixed_sub is not sub:
                    changed = True
                subs.append(fixed_sub)
                it.Next()
            if changed:
                rebuilt = TopoDS_Compound()
                bb_sub = BRep_Builder()
                bb_sub.MakeCompound(rebuilt)
                for s_item in subs:
                    bb_sub.Add(rebuilt, s_item)
                return rebuilt
        return shape

    def _orient_shell_outward(shell: Any) -> tuple[Any, float] | None:
        ms = BRepBuilderAPI_MakeSolid(shell)
        if not ms.IsDone():
            return None
        solid = ms.Solid()
        sfix = ShapeFix_Solid(solid)
        sfix.Perform()
        fixed_solid = sfix.Solid()
        vol = _signed_volume(fixed_solid)
        if vol < 0.0:
            fixed_solid = _reversed_shape(fixed_solid)
            vol = -vol
        exp_sh = TopExp_Explorer(fixed_solid, TopAbs_SHELL)
        if not exp_sh.More():
            return None
        outward_sh = TopoDS.Shell_s(exp_sh.Current())
        # Verify the extracted shell itself produces a positive-volume solid (guards orientation composition nuances)
        ms_chk = BRepBuilderAPI_MakeSolid(outward_sh)
        if ms_chk.IsDone():
            chk_vol = _signed_volume(ms_chk.Solid())
            if chk_vol < 0.0:
                outward_sh = TopoDS.Shell_s(outward_sh.Reversed())
                vol = -chk_vol
            else:
                vol = chk_vol
        return outward_sh, vol

    def _box_holds(outer: Any, inner: Any) -> bool:
        from OCP.Bnd import Bnd_Box
        from OCP.BRepBndLib import BRepBndLib

        box_o, box_i = Bnd_Box(), Bnd_Box()
        BRepBndLib.Add_s(outer, box_o)
        BRepBndLib.Add_s(inner, box_i)
        lo, hi = box_o.Get(), box_i.Get()
        return all(lo[k] <= hi[k] and hi[k + 3] <= lo[k + 3] for k in range(3))

    def _sphere_cap_face(face_id: int, sphere_nums: list[float]) -> Any | None:
        """Exact face for a sphere trimmed by a single circle, on the material side of that circle.

        Such a face has two valid sides. Trimming a Geom_SphericalSurface with the circle lets OCCT pick either
        one (it picked the wrong one for cuts off the sphere's +Z pole). Instead, the side is taken from the ACIS
        senses (edge x coedge x face), and the face is built as a sphere segment from the circle's latitude to the
        pole on that side, with the pole axis along the circle normal.
        """
        frec = model.records[face_id]
        loop_ids = _walk_linked(_find_ref_by_type(model, frec, "loop"), "loop")
        if len(loop_ids) != 1:
            return None
        co_ids = _walk_linked(_find_ref_by_type(model, model.records[loop_ids[0]], "coedge"), "coedge")
        if len(co_ids) != 1:
            return None
        crec = model.records[co_ids[0]]
        eid = _find_ref_by_type(model, crec, "edge")
        if eid is None:
            return None
        erec = model.records[eid]
        curve_id = next(
            (
                r
                for r in _payload_refs(erec)
                if r >= 0 and r in model.records and model.records[r].entity_type == "ellipse-curve"
            ),
            None,
        )
        if curve_id is None:
            return None
        cn = _payload_floats_and_vecs(model.records[curve_id])
        if len(cn) < 10 or abs(abs(float(cn[9])) - 1.0) > 1e-6:
            return None  # not a circle
        sign = 1.0
        for rec in (erec, crec, frec):
            if not _sense_is_forward(rec, True):
                sign = -sign
        circle_center = (cn[0], cn[1], cn[2])
        pole = _v_scale(_v_norm((cn[3], cn[4], cn[5])), sign)
        sphere_center = (sphere_nums[0], sphere_nums[1], sphere_nums[2])
        radius = abs(sphere_nums[3])
        height = _v_dot(_v_sub(circle_center, sphere_center), pole) / radius
        latitude = math.asin(max(-1.0, min(1.0, height)))
        segment = BRepPrimAPI_MakeSphere(_gp_ax2(sphere_center, pole), radius, latitude, 0.5 * math.pi).Shape()
        exp_f = TopExp_Explorer(segment, TopAbs_FACE)
        while exp_f.More():
            face = TopoDS.Face_s(exp_f.Current())
            if BRepAdaptor_Surface(face).GetType() == GeomAbs_Sphere:
                return face
            exp_f.Next()
        return None

    def _build_raw_shells(shell_ids: list[int]) -> tuple[list[Any], Any | None, bool]:
        face_ids: list[int] = []
        for sid in shell_ids:
            face_ids.extend(_collect_shell_faces(sid))
        if not face_ids:
            return [], None, False

        # Fast-path exact primitives when a single closed analytical face has 0 boundary loops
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
                    sh = BRepPrimAPI_MakeSphere(_gp_pnt((nums[0], nums[1], nums[2])), abs(nums[3])).Shell()
                    return [sh], None, False
                if s_rec.entity_type == "torus-surface" and len(nums) >= 8:
                    ax2 = _gp_ax2((nums[0], nums[1], nums[2]), (nums[3], nums[4], nums[5]))
                    sh = BRepPrimAPI_MakeTorus(ax2, abs(nums[6]), abs(nums[7])).Shell()
                    return [sh], None, False

        sewing = BRepBuilderAPI_Sewing(5e-2 if len(shell_ids) > 1 else 1e-3)
        built_faces = 0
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
                x_hint = (nums[6], nums[7], nums[8]) if len(nums) >= 9 else None
                gsurf = Geom_Plane(_gp_ax3((nums[0], nums[1], nums[2]), (nums[3], nums[4], nums[5]), x_hint))
            elif stype == "cone-surface" and len(nums) >= 12:
                root = (nums[0], nums[1], nums[2])
                axis = _v_norm((nums[3], nums[4], nums[5]))
                major = (nums[6], nums[7], nums[8])
                ratio = float(nums[9]) if abs(nums[9]) > 1e-12 else 1.0
                sin_a = float(nums[10])
                cos_a = float(nums[11])
                r_maj = _v_len(major)
                if len(wires) == 2 and abs(ratio - 1.0) <= 1e-5 and abs(sin_a) < 1e-8:
                    # Circular cylinder between two rings: trim the exact cylinder with both rings. A ruled loft is
                    # only exact when the rings are parallel; where a sweep mitres, a ring is a tilted ellipse and
                    # the loft cuts the corner (the swept solid comes out too small).
                    cyl_face = BRepBuilderAPI_MakeFace(
                        Geom_CylindricalSurface(_gp_ax3(root, axis, major), r_maj), wires[0], True
                    )
                    if cyl_face.IsDone():
                        cyl_face.Add(wires[1])
                        cyl_fix = ShapeFix_Face(cyl_face.Face())
                        cyl_fix.Perform()
                        sewing.Add(cyl_fix.Face())
                        built_faces += 1
                        continue
                if len(wires) == 2:
                    # Two-ring cylindrical/conical/elliptical frustum: build exact ruled OCCT surface between the 2 exact wires
                    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

                    loft = BRepOffsetAPI_ThruSections(False, True)
                    loft.AddWire(wires[0])
                    loft.AddWire(wires[1])
                    loft.Build()
                    if loft.IsDone():
                        exp_f = TopExp_Explorer(loft.Shape(), TopAbs_FACE)
                        while exp_f.More():
                            sewing.Add(TopoDS.Face_s(exp_f.Current()))
                            built_faces += 1
                            exp_f.Next()
                        continue
                if abs(ratio - 1.0) > 1e-5:
                    warnings.append(f"OCCT: elliptical cone-surface on face ${fid} skipped.")
                    continue
                elif abs(sin_a) < 1e-8:
                    # Exact cylinder
                    ax3 = _gp_ax3(root, axis, major)
                    gsurf = Geom_CylindricalSurface(ax3, r_maj)
                else:
                    # Exact circular cone (OCCT semi-angle is in (-pi/2, pi/2); apex direction determines sign)
                    semi_angle = math.atan2(sin_a, abs(cos_a))
                    # In ACIS: r(z) = r_maj + z * tan(semi_angle) where sin_a < 0 tapers toward +axis
                    ax_dir = axis if sin_a > 0.0 else _v_scale(axis, -1.0)
                    ax3 = _gp_ax3(root, ax_dir, major)
                    gsurf = Geom_ConicalSurface(ax3, abs(semi_angle), r_maj)
                    if apex_pts and len(wires) == 1:
                        # Build exact conical face from apex to base circle wire via ThruSections
                        from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeVertex
                        from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections

                        loft = BRepOffsetAPI_ThruSections(False, True)
                        loft.AddWire(wires[0])
                        loft.AddVertex(BRepBuilderAPI_MakeVertex(_gp_pnt(apex_pts[0])).Vertex())
                        loft.Build()
                        if loft.IsDone():
                            exp_f = TopExp_Explorer(loft.Shape(), TopAbs_FACE)
                            while exp_f.More():
                                sewing.Add(TopoDS.Face_s(exp_f.Current()))
                                built_faces += 1
                                exp_f.Next()
                            continue
            elif stype == "torus-surface" and len(nums) >= 8:
                center = (nums[0], nums[1], nums[2])
                normal = _v_norm((nums[3], nums[4], nums[5]))
                if len(wires) == 2:
                    # Two-ring trimmed toroidal elbow: revolve wire[0] around torus axis to wire[1]
                    from OCP.Bnd import Bnd_Box
                    from OCP.BRepBndLib import BRepBndLib
                    from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
                    from OCP.gp import gp_Ax1

                    def _wire_center(w: Any) -> tuple[float, float, float]:
                        bx = Bnd_Box()
                        BRepBndLib.Add_s(w, bx)
                        x0, y0, z0, x1, y1, z1 = bx.Get()
                        return ((x0 + x1) * 0.5, (y0 + y1) * 0.5, (z0 + z1) * 0.5)

                    u_ax, v_ax, _ = _plane_basis(normal)
                    c0 = _v_sub(_wire_center(wires[0]), center)
                    c1 = _v_sub(_wire_center(wires[1]), center)
                    u0 = math.atan2(_v_dot(c0, v_ax), _v_dot(c0, u_ax))
                    u1 = math.atan2(_v_dot(c1, v_ax), _v_dot(c1, u_ax))
                    du = u1 - u0
                    while du > math.pi:
                        du -= 2.0 * math.pi
                    while du <= -math.pi:
                        du += 2.0 * math.pi
                    ax1 = gp_Ax1(_gp_pnt(center), _gp_dir(normal if du >= 0.0 else _v_scale(normal, -1.0)))
                    rev = BRepPrimAPI_MakeRevol(wires[0], ax1, abs(du))
                    rev.Build()
                    if rev.IsDone():
                        exp_f = TopExp_Explorer(rev.Shape(), TopAbs_FACE)
                        while exp_f.More():
                            sewing.Add(TopoDS.Face_s(exp_f.Current()))
                            built_faces += 1
                            exp_f.Next()
                        continue
                ax3 = _gp_ax3(center, normal)
                gsurf = Geom_ToroidalSurface(ax3, abs(nums[6]), abs(nums[7]))
            elif stype == "sphere-surface" and len(nums) >= 4:
                cap = _sphere_cap_face(fid, nums)
                if cap is not None:
                    sewing.Add(cap)
                    built_faces += 1
                    continue
                ax3 = _gp_ax3((nums[0], nums[1], nums[2]), (0.0, 0.0, 1.0))
                gsurf = Geom_SphericalSurface(ax3, abs(nums[3]))
            elif stype == "spline-surface":
                bss = parse_acis_bspline_surface(s_rec.tokens, subtype_table)
                if bss is None:
                    warnings.append(f"OCCT: spline-surface ${surf_id} missing bs3_surface.")
                    continue
                lin_ell = extract_skinsur_linear_ellipse(s_rec.tokens, subtype_table)
                lin_ext = _detect_linear_v_extrusion(bss)
                extrapolated_v = False
                if lin_ext is not None and wires:
                    from OCP.Bnd import Bnd_Box
                    from OCP.BRepBndLib import BRepBndLib

                    dv_ext, dv_len = lin_ext
                    p0_ref = bss.poles[0][0]
                    inv_dv2 = 1.0 / (dv_len * dv_len)
                    bx = Bnd_Box()
                    for w in wires:
                        BRepBndLib.Add_s(w, bx)
                    x0, y0, z0, x1, y1, z1 = bx.Get()
                    corners = [(cx, cy, cz) for cx in (x0, x1) for cy in (y0, y1) for cz in (z0, z1)]
                    s_vals = [_v_dot(_v_sub(c, p0_ref), dv_ext) * inv_dv2 for c in corners]
                    if min(s_vals) < -1e-3 or max(s_vals) > 1.0 + 1e-3:
                        extrapolated_v = True

                if lin_ell is not None and extrapolated_v:
                    from OCP.Geom import Geom_SurfaceOfLinearExtrusion

                    c0_e, n0_e, m0_e, r_ratio_e, dv_e = lin_ell
                    r_maj_e = _v_len(m0_e)
                    r_min_e = r_maj_e * r_ratio_e
                    minor_e = _v_scale(_v_cross(n0_e, m0_e), r_ratio_e)
                    if abs(r_ratio_e - 1.0) <= 1e-6:
                        g_base = Geom_Circle(gp_Circ(_gp_ax2(c0_e, n0_e, m0_e), r_maj_e))
                    elif r_maj_e >= r_min_e:
                        g_base = Geom_Ellipse(gp_Elips(_gp_ax2(c0_e, n0_e, m0_e), r_maj_e, r_min_e))
                    else:
                        g_base = Geom_Ellipse(gp_Elips(_gp_ax2(c0_e, n0_e, minor_e), r_min_e, r_maj_e))
                    gsurf = Geom_SurfaceOfLinearExtrusion(g_base, _gp_dir(dv_e))
                elif lin_ext is not None and extrapolated_v:
                    from OCP.Geom import Geom_SurfaceOfLinearExtrusion

                    dv_ext, _ = lin_ext
                    nu = len(bss.poles[0])
                    arr_p1 = TColgp_Array1OfPnt(1, nu)
                    for iu in range(nu):
                        arr_p1.SetValue(iu + 1, _gp_pnt(bss.poles[0][iu]))
                    arr_uk1 = TColStd_Array1OfReal(1, len(bss.u_distinct))
                    arr_um1 = TColStd_Array1OfInteger(1, len(bss.u_distinct))
                    for i_k, (kv, mv) in enumerate(zip(bss.u_distinct, bss.u_occt_mults), 1):
                        arr_uk1.SetValue(i_k, float(kv))
                        arr_um1.SetValue(i_k, int(mv))
                    if bss.rational:
                        arr_w1 = TColStd_Array1OfReal(1, nu)
                        for iu in range(nu):
                            arr_w1.SetValue(iu + 1, float(bss.weights[0][iu]))
                        u_curve = Geom_BSplineCurve(arr_p1, arr_w1, arr_uk1, arr_um1, bss.u_degree, False)
                    else:
                        u_curve = Geom_BSplineCurve(arr_p1, arr_uk1, arr_um1, bss.u_degree, False)
                    gsurf = Geom_SurfaceOfLinearExtrusion(u_curve, _gp_dir(dv_ext))
                else:
                    nv = len(bss.poles)
                    nu = len(bss.poles[0])
                    arr_p = TColgp_Array2OfPnt(1, nu, 1, nv)
                    for iu in range(nu):
                        for iv in range(nv):
                            arr_p.SetValue(iu + 1, iv + 1, _gp_pnt(bss.poles[iv][iu]))
                    arr_uk = TColStd_Array1OfReal(1, len(bss.u_distinct))
                    arr_um = TColStd_Array1OfInteger(1, len(bss.u_distinct))
                    for i_k, (kv, mv) in enumerate(zip(bss.u_distinct, bss.u_occt_mults), 1):
                        arr_uk.SetValue(i_k, float(kv))
                        arr_um.SetValue(i_k, int(mv))
                    arr_vk = TColStd_Array1OfReal(1, len(bss.v_distinct))
                    arr_vm = TColStd_Array1OfInteger(1, len(bss.v_distinct))
                    for i_k, (kv, mv) in enumerate(zip(bss.v_distinct, bss.v_occt_mults), 1):
                        arr_vk.SetValue(i_k, float(kv))
                        arr_vm.SetValue(i_k, int(mv))
                    if bss.rational:
                        arr_w = TColStd_Array2OfReal(1, nu, 1, nv)
                        for iu in range(nu):
                            for iv in range(nv):
                                arr_w.SetValue(iu + 1, iv + 1, float(bss.weights[iv][iu]))
                        gsurf = Geom_BSplineSurface(
                            arr_p, arr_w, arr_uk, arr_vk, arr_um, arr_vm, bss.u_degree, bss.v_degree, False, False
                        )
                    else:
                        gsurf = Geom_BSplineSurface(
                            arr_p, arr_uk, arr_vk, arr_um, arr_vm, bss.u_degree, bss.v_degree, False, False
                        )
            else:
                warnings.append(f"OCCT: unsupported surface '{stype}' on face ${fid}.")
                continue

            if gsurf is None or not wires:
                reason = "no boundary wire" if gsurf is not None else "no surface geometry"
                warnings.append(f"OCCT: face ${fid} ({stype}) skipped: {reason}; the shell will be open.")
                continue

            if len(wires) == 1:
                mf = BRepBuilderAPI_MakeFace(gsurf, wires[0], True)
            else:
                # For planar or NURBS faces with holes, choose largest bounding box wire as outer wire
                if stype in ("plane-surface", "spline-surface"):
                    from OCP.Bnd import Bnd_Box
                    from OCP.BRepBndLib import BRepBndLib

                    def _wire_diag(w: Any) -> float:
                        box = Bnd_Box()
                        BRepBndLib.Add_s(w, box)
                        xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
                        return (xmax - xmin) ** 2 + (ymax - ymin) ** 2 + (zmax - zmin) ** 2

                    wires_sorted = sorted(wires, key=_wire_diag, reverse=True)
                    mf = BRepBuilderAPI_MakeFace(gsurf, wires_sorted[0], True)
                    for hw in wires_sorted[1:]:
                        mf.Add(hw)
                else:
                    mf = BRepBuilderAPI_MakeFace(gsurf, 1e-6)
                    for w in wires:
                        mf.Add(w)

            if not mf.IsDone() and stype == "spline-surface":
                # Fallback: untrimmed full NURBS patch if periodic seam wire couldn't trim automatically
                mf = BRepBuilderAPI_MakeFace(gsurf, 1e-3)

            if not mf.IsDone():
                warnings.append(f"OCCT: BRepBuilderAPI_MakeFace failed on face ${fid} ({stype}).")
                continue

            face = mf.Face()
            try:
                sf = ShapeFix_Face(face)
                sf.FixOrientation()
                sf.Perform()
                face = sf.Face()
            except Exception:  # noqa: BLE001
                if len(wires) >= 1:
                    outer_w = (
                        wires_sorted[0] if len(wires) > 1 and stype in ("plane-surface", "spline-surface") else wires[0]
                    )
                    inner_ws = (
                        wires_sorted[1:]
                        if len(wires) > 1 and stype in ("plane-surface", "spline-surface")
                        else wires[1:]
                    )
                    mf2 = BRepBuilderAPI_MakeFace(gsurf, TopoDS.Wire_s(outer_w.Reversed()), True)
                    for hw in inner_ws:
                        mf2.Add(TopoDS.Wire_s(hw))
                    if mf2.IsDone():
                        face = mf2.Face()
                        try:
                            sf2 = ShapeFix_Face(face)
                            sf2.FixOrientation()
                            sf2.Perform()
                            face = sf2.Face()
                        except Exception:  # noqa: BLE001
                            warnings.append(f"OCCT: ShapeFix_Face fallback on reversed face ${fid}.")
            sewing.Add(face)
            built_faces += 1

        if built_faces == 0:
            return [], None, is_double

        sewing.Perform()
        sewed = sewing.SewedShape()
        if is_double or entity_type != "3DSOLID":
            return [], sewed, is_double

        shells: list[Any] = []
        exp_sh = TopExp_Explorer(sewed, TopAbs_SHELL)
        while exp_sh.More():
            shells.append(TopoDS.Shell_s(exp_sh.Current()))
            exp_sh.Next()
        if not shells:
            return [], sewed, is_double
        return shells, None, is_double

    def _finalize_shape(shape: Any, mat: Any, trans: Any, scale: float, disable_fix_solid: bool) -> Any:
        sfs = ShapeFix_Shape(shape)
        if disable_fix_solid and shape.ShapeType() == TopAbs_SOLID:
            sfs.FixSolidMode = 0
        sfs.Perform()
        fixed = _ensure_positive_solid_orientation(sfs.Shape())
        transformed = _apply_occt_transform(fixed, mat, trans, scale, units_mm)
        return _ensure_positive_solid_orientation(transformed)

    def _assemble_lump_shape(
        shell_groups: list[list[int]],
        mat: Any,
        trans: Any,
        scale: float,
        reflect: bool,
    ) -> Any | None:
        del reflect
        closed_shells: list[list[Any]] = []
        sheet_shapes: list[Any] = []
        saw_double = False

        for grp in shell_groups:
            shells, sheet, is_dbl = _build_raw_shells(grp)
            if is_dbl:
                saw_double = True
            if shells:
                closed_shells.append(shells)
            if sheet is not None:
                sheet_shapes.append(sheet)

        built_lump_parts: list[Any] = []
        if not saw_double and entity_type == "3DSOLID" and closed_shells:
            # Sewing returns one shell per connected piece. Bodies that touch only at a vertex or along an edge
            # (one non-manifold ACIS shell) come back as several shells. Those are pieces of material side by side,
            # not hollow spaces: only the further ACIS shells of the lump bound hollow spaces.
            pieces_per_shell: list[list[tuple[Any, float]]] = []
            for shells in closed_shells:
                pieces = [item for item in map(_orient_shell_outward, shells) if item is not None and item[1] > 0.0]
                if pieces:
                    pieces_per_shell.append(sorted(pieces, key=lambda pair: pair[1], reverse=True))
            pieces_per_shell.sort(key=lambda pieces: sum(vol for _, vol in pieces), reverse=True)
            outer_pieces = pieces_per_shell[0] if pieces_per_shell else []
            hollow_items = [item for pieces in pieces_per_shell[1:] for item in pieces]
            inner_by_piece: list[list[tuple[Any, float]]] = [[] for _ in outer_pieces]
            for item in hollow_items:
                # a hollow space belongs to the smallest outer piece whose bounding box holds it
                holders = [i for i, (sh, _) in enumerate(outer_pieces) if _box_holds(sh, item[0])]
                inner_by_piece[max(holders) if holders else 0].append(item)
            for (outer_sh, outer_vol), inner_items in zip(outer_pieces, inner_by_piece):
                ms = BRepBuilderAPI_MakeSolid(outer_sh)
                for inner_sh, _ in inner_items:
                    ms.Add(TopoDS.Shell_s(inner_sh.Reversed()))
                if ms.IsDone():
                    raw_solid = ms.Solid()
                    if not inner_items:
                        sfix = ShapeFix_Solid(raw_solid)
                        sfix.Perform()
                        cand = sfix.Solid()
                        if _signed_volume(cand) < 0.0:
                            cand = _reversed_shape(cand)
                        result_shape = cand
                    else:
                        expected_vol = outer_vol - sum(iv for _, iv in inner_items)
                        sfix = ShapeFix_Solid(raw_solid)
                        sfix.FixShellOrientationMode = 0
                        sfix.Perform()
                        cand = sfix.Solid()
                        if _signed_volume(cand) < 0.0:
                            cand = _reversed_shape(cand)
                        tol_v = max(1e-2, 1e-3 * outer_vol)
                        cand_ok = (
                            bool(BRepCheck_Analyzer(cand).IsValid())
                            and abs(_signed_volume(cand) - expected_vol) <= tol_v
                        )
                        if cand_ok:
                            result_shape = cand
                        elif (
                            bool(BRepCheck_Analyzer(raw_solid).IsValid())
                            and abs(_signed_volume(raw_solid) - expected_vol) <= tol_v
                        ):
                            result_shape = raw_solid
                        else:
                            result_shape = cand
                    built_lump_parts.append(
                        _finalize_shape(
                            result_shape,
                            mat,
                            trans,
                            scale,
                            disable_fix_solid=bool(inner_items or BRepCheck_Analyzer(result_shape).IsValid()),
                        )
                    )
        for sheet in sheet_shapes:
            built_lump_parts.append(_finalize_shape(sheet, mat, trans, scale, disable_fix_solid=False))

        if not built_lump_parts:
            return None
        if len(built_lump_parts) == 1:
            return built_lump_parts[0]
        comp_l = TopoDS_Compound()
        bb_l = BRep_Builder()
        bb_l.MakeCompound(comp_l)
        for part in built_lump_parts:
            bb_l.Add(comp_l, part)
        return comp_l

    def _apply_occt_transform(shp: Any, mat: Any, trans: Any, scale: float, umm: float) -> Any:
        r0, r1, r2 = mat
        # Check if identity
        is_id = (
            abs(r0[0] - 1.0) < 1e-12
            and abs(r1[1] - 1.0) < 1e-12
            and abs(r2[2] - 1.0) < 1e-12
            and abs(r0[1]) + abs(r0[2]) + abs(r1[0]) + abs(r1[2]) + abs(r2[0]) + abs(r2[1]) < 1e-12
            and abs(trans[0]) + abs(trans[1]) + abs(trans[2]) < 1e-12
            and abs(scale * umm - 1.0) < 1e-12
        )
        if is_id:
            return shp
        gtrsf = gp_GTrsf()
        s = scale * umm
        # ACIS p' = (p * M) * scale + trans -> column j of OCCT matrix is r_j * s
        gtrsf.SetValue(1, 1, r0[0] * s)
        gtrsf.SetValue(1, 2, r1[0] * s)
        gtrsf.SetValue(1, 3, r2[0] * s)
        gtrsf.SetValue(1, 4, trans[0] * umm)
        gtrsf.SetValue(2, 1, r0[1] * s)
        gtrsf.SetValue(2, 2, r1[1] * s)
        gtrsf.SetValue(2, 3, r2[1] * s)
        gtrsf.SetValue(2, 4, trans[1] * umm)
        gtrsf.SetValue(3, 1, r0[2] * s)
        gtrsf.SetValue(3, 2, r1[2] * s)
        gtrsf.SetValue(3, 3, r2[2] * s)
        gtrsf.SetValue(3, 4, trans[2] * umm)
        try:
            # Prefer rigid gp_Trsf when orthogonal with positive uniform scale
            det = _v_dot(r0, _v_cross(r1, r2))
            if abs(det - 1.0) < 1e-6 and s > 0.0:
                trsf = gp_Trsf()
                trsf.SetValues(
                    r0[0],
                    r1[0],
                    r2[0],
                    trans[0],
                    r0[1],
                    r1[1],
                    r2[1],
                    trans[1],
                    r0[2],
                    r1[2],
                    r2[2],
                    trans[2],
                )
                shp_t = BRepBuilderAPI_Transform(shp, trsf, True).Shape()
                if abs(s - 1.0) > 1e-9:
                    st = gp_Trsf()
                    st.SetScale(_gp_pnt((0.0, 0.0, 0.0)), s)
                    shp_t = BRepBuilderAPI_Transform(shp_t, st, True).Shape()
                return shp_t
        except Exception:  # noqa: BLE001
            warnings.append("OCCT: falling back to BRepBuilderAPI_GTransform for body transform.")
        return BRepBuilderAPI_GTransform(shp, gtrsf, True).Shape()

    built_shapes: list[Any] = []
    body_ids = [idx for idx, r in sorted(model.records.items()) if r.entity_type == "body"]
    for bid in body_ids:
        brec = model.records[bid]
        tref = _find_ref_by_type(model, brec, "transform")
        mat, trans, scale, reflect = _extract_transform(model, tref)
        lump_head = _find_ref_by_type(model, brec, "lump")
        body_lumps: list[list[int]] = []
        for lid in _walk_linked(lump_head, "lump"):
            shell_head = _find_ref_by_type(model, model.records[lid], "shell")
            lump_shells = _walk_linked(shell_head, "shell")
            if lump_shells:
                body_lumps.append(lump_shells)
        all_shells = [sid for ls in body_lumps for sid in ls]
        # If every lump holds a single wired face (e.g., Vectorworks multi-lump B-Rep), sew all faces together.
        # Loop-less closed sphere/torus shells (e.g., SPHERE_SHELL) must stay separate shells per lump.
        all_single_wired_face = (
            len(all_shells) > 1
            and all(len(_collect_shell_faces(sid)) == 1 for sid in all_shells)
            and all(bool(_build_wires(_collect_shell_faces(sid)[0])[0]) for sid in all_shells)
        )
        if all_single_wired_face:
            sh = _assemble_lump_shape([all_shells], mat, trans, scale, reflect)
            if sh is not None:
                built_shapes.append(sh)
        else:
            for lump_shells in body_lumps:
                sh = _assemble_lump_shape([[sid] for sid in lump_shells], mat, trans, scale, reflect)
                if sh is not None:
                    built_shapes.append(sh)

    if not built_shapes:
        return OCCTSolidResult(
            name=name,
            entity_type=entity_type,
            source_format=model.source_format,
            shape=None,
            is_solid=False,
            is_valid_brep=False,
            face_count=0,
            exact_volume_mm3=0.0,
            warnings=warnings,
        )

    if entity_type == "3DSOLID" and len(built_shapes) > 1:
        solid_shapes = [s for s in built_shapes if TopExp_Explorer(s, TopAbs_SOLID).More()]
        if solid_shapes and len(solid_shapes) < len(built_shapes):
            built_shapes = solid_shapes

    if len(built_shapes) == 1:
        final_shape = _ensure_positive_solid_orientation(built_shapes[0])
    else:
        comp = TopoDS_Compound()
        bb = BRep_Builder()
        bb.MakeCompound(comp)
        for s in built_shapes:
            bb.Add(comp, s)
        final_shape = _ensure_positive_solid_orientation(comp)

    exp_f = TopExp_Explorer(final_shape, TopAbs_FACE)
    f_cnt = 0
    while exp_f.More():
        f_cnt += 1
        exp_f.Next()

    exp_s = TopExp_Explorer(final_shape, TopAbs_SOLID)
    has_solid = exp_s.More()
    valid = bool(BRepCheck_Analyzer(final_shape).IsValid())
    vol = 0.0
    if has_solid:
        exp_vol = TopExp_Explorer(final_shape, TopAbs_SOLID)
        while exp_vol.More():
            props = GProp_GProps()
            BRepGProp.VolumeProperties_s(exp_vol.Current(), props, 1e-7)
            vol += abs(float(props.Mass()))
            exp_vol.Next()

    return OCCTSolidResult(
        name=name,
        entity_type=entity_type,
        source_format=model.source_format,
        shape=final_shape,
        is_solid=has_solid,
        is_valid_brep=valid,
        face_count=f_cnt,
        exact_volume_mm3=vol,
        warnings=warnings,
    )


def _apply_occt_insert_placement(shape: Any, ins: DxfInsertPlacement) -> Any:
    """Apply a DXF INSERT placement (scale, Z-rotation, translation) to an OCCT shape."""
    from OCP.BRepBuilderAPI import BRepBuilderAPI_GTransform, BRepBuilderAPI_Transform
    from OCP.gp import gp_GTrsf, gp_Trsf

    sx, sy, sz = ins.scale
    tx, ty, tz = ins.position
    rad = math.radians(ins.rotation_deg)
    ca, sa = math.cos(rad), math.sin(rad)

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

    if abs(sx - sy) < 1e-9 and abs(sy - sz) < 1e-9 and sx > 0.0:
        trsf = gp_Trsf()
        trsf.SetValues(
            ca,
            -sa,
            0.0,
            tx,
            sa,
            ca,
            0.0,
            ty,
            0.0,
            0.0,
            1.0,
            tz,
        )
        out = BRepBuilderAPI_Transform(shape, trsf, True).Shape()
        if abs(sx - 1.0) > 1e-9:
            from OCP.gp import gp_Pnt

            st = gp_Trsf()
            st.SetScale(gp_Pnt(tx, ty, tz), sx)
            out = BRepBuilderAPI_Transform(out, st, True).Shape()
        return out

    gtrsf = gp_GTrsf()
    gtrsf.SetValue(1, 1, sx * ca)
    gtrsf.SetValue(1, 2, -sy * sa)
    gtrsf.SetValue(1, 3, 0.0)
    gtrsf.SetValue(1, 4, tx)
    gtrsf.SetValue(2, 1, sx * sa)
    gtrsf.SetValue(2, 2, sy * ca)
    gtrsf.SetValue(2, 3, 0.0)
    gtrsf.SetValue(2, 4, ty)
    gtrsf.SetValue(3, 1, 0.0)
    gtrsf.SetValue(3, 2, 0.0)
    gtrsf.SetValue(3, 3, sz)
    gtrsf.SetValue(3, 4, tz)
    return BRepBuilderAPI_GTransform(shape, gtrsf, True).Shape()


def dxf_to_occt_shapes(
    path: str | Path,
    include_blocks: bool = True,
    resolve_inserts: bool = True,
    apply_header_units: bool = True,
) -> list[OCCTSolidResult]:
    """Load a DXF, SAT, or SAB file and reconstruct exact OpenCASCADE B-Rep shapes."""
    from OCP.BRepCheck import BRepCheck_Analyzer
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    loaded = load_acis_models(path, include_blocks=include_blocks, resolve_inserts=resolve_inserts)
    results: list[OCCTSolidResult] = []
    cached_by_model: dict[int, OCCTSolidResult] = {}

    for lm in loaded:
        mkey = id(lm.model)
        if mkey not in cached_by_model:
            cached_by_model[mkey] = build_occt_shape_from_model(
                lm.model,
                name=lm.name,
                entity_type=lm.entity_type,
                apply_header_units=apply_header_units,
            )
        base_res = cached_by_model[mkey]
        if lm.insert_placement is not None and base_res.shape is not None:
            placed_shape = _apply_occt_insert_placement(base_res.shape, lm.insert_placement)
            exp_f = TopExp_Explorer(placed_shape, TopAbs_FACE)
            f_cnt = 0
            while exp_f.More():
                f_cnt += 1
                exp_f.Next()
            has_solid = TopExp_Explorer(placed_shape, TopAbs_SOLID).More()
            valid = bool(BRepCheck_Analyzer(placed_shape).IsValid())
            vol = 0.0
            if has_solid:
                exp_vol = TopExp_Explorer(placed_shape, TopAbs_SOLID)
                while exp_vol.More():
                    props = GProp_GProps()
                    BRepGProp.VolumeProperties_s(exp_vol.Current(), props, 1e-7)
                    vol += abs(float(props.Mass()))
                    exp_vol.Next()
            results.append(
                OCCTSolidResult(
                    name=lm.name,
                    entity_type=base_res.entity_type,
                    source_format=base_res.source_format,
                    shape=placed_shape,
                    is_solid=has_solid,
                    is_valid_brep=valid,
                    face_count=f_cnt,
                    exact_volume_mm3=vol,
                    warnings=list(base_res.warnings),
                )
            )
        else:
            results.append(base_res)
    return results


def export_step(results_or_shape: Any, out_path: str | Path) -> Path:
    """Export one or more OCCTSolidResult or TopoDS_Shape objects to a STEP file."""
    from OCP.BRep import BRep_Builder
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
    from OCP.TopoDS import TopoDS_Compound

    shapes: list[Any] = []
    if isinstance(results_or_shape, OCCTSolidResult):
        if results_or_shape.shape is not None:
            shapes.append(results_or_shape.shape)
    elif isinstance(results_or_shape, (list, tuple)):
        for item in results_or_shape:
            if isinstance(item, OCCTSolidResult):
                if item.shape is not None:
                    shapes.append(item.shape)
            elif item is not None:
                shapes.append(item)
    elif results_or_shape is not None:
        shapes.append(results_or_shape)

    if not shapes:
        raise ValueError("No valid OpenCASCADE shapes available for STEP export.")

    if len(shapes) == 1:
        target_shape = shapes[0]
    else:
        compound = TopoDS_Compound()
        builder = BRep_Builder()
        builder.MakeCompound(compound)
        for shp in shapes:
            builder.Add(compound, shp)
        target_shape = compound

    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    writer = STEPControl_Writer()
    writer.Transfer(target_shape, STEPControl_AsIs)
    status = writer.Write(str(p))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"OpenCASCADE STEP export failed with status {status} for {p}")
    return p


def verify_real_autocad_with_occt(fixtures_dir: Path, out_dir: Path) -> dict[str, Any]:
    """Run live OpenCASCADE BRepCheck_Analyzer verification & STEP export on real AutoCAD fixtures."""
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer

    out_dir.mkdir(parents=True, exist_ok=True)
    report: dict[str, Any] = {"solids": [], "valid_brep_solids": 0, "total_3dsolids": 0, "step_files": []}

    for dxf_path in sorted(fixtures_dir.glob("*.dxf")):
        ents = extract_dxf_3dsolids(dxf_path, include_blocks=True)
        for idx, ent in enumerate(ents, 1):
            if ent.entity_type not in ("3DSOLID", "EXTRUDEDSURFACE"):
                continue
            is_solid_ent = ent.entity_type == "3DSOLID"
            if is_solid_ent:
                report["total_3dsolids"] += 1
            name = f"{dxf_path.stem}__{ent.entity_type}_{ent.handle or idx}"
            model = parse_acis_sab(ent.sab_bytes) if ent.format_kind == "sab" else parse_acis_sat(ent.sat_text)
            res = build_occt_shape_from_model(model, name=name, entity_type=ent.entity_type)
            if is_solid_ent and res.is_solid and res.is_valid_brep:
                report["valid_brep_solids"] += 1
            row = {
                "file": dxf_path.name,
                "name": name,
                "entity_type": ent.entity_type,
                "format": ent.format_kind,
                "is_solid": res.is_solid,
                "is_valid_brep": res.is_valid_brep,
                "occt_faces": res.face_count,
                "occt_exact_volume_mm3": round(res.exact_volume_mm3, 3),
                "warnings": res.warnings,
            }
            report["solids"].append(row)
            if (
                res.shape is not None
                and res.is_valid_brep
                and (
                    dxf_path.name in ("ezdxf_3dsolids.dxf", "jscad_acad2017_3Dshapes.dxf", "ezdxf_sphere.dxf")
                    or (dxf_path.name == "jscad_acad2017_3Dlines.dxf" and ent.handle == "123")
                )
            ):
                step_p = out_dir / f"{name}.step"
                writer = STEPControl_Writer()
                writer.Transfer(res.shape, STEPControl_AsIs)
                if writer.Write(str(step_p)) == IFSelect_RetDone:
                    report["step_files"].append(str(step_p))

    for sat_path in sorted(fixtures_dir.glob("*.sat")):
        model = parse_acis_sat(sat_path.read_text(encoding="utf-8", errors="ignore"))
        if not any(r.entity_type == "body" for r in model.records.values()):
            continue
        is_sheet_sat = "nurbs_rational" in sat_path.name
        if not is_sheet_sat:
            report["total_3dsolids"] += 1
        try:
            res = build_occt_shape_from_model(
                model,
                name=sat_path.stem,
                entity_type="SURFACE" if is_sheet_sat else "3DSOLID",
            )
        except Exception as ex:  # noqa: BLE001
            res = OCCTSolidResult(
                name=sat_path.stem,
                entity_type="3DSOLID",
                source_format="sat",
                shape=None,
                is_solid=False,
                is_valid_brep=False,
                face_count=0,
                exact_volume_mm3=0.0,
                warnings=[f"OCCT exception: {ex}"],
            )
        if not is_sheet_sat and res.is_solid and res.is_valid_brep:
            report["valid_brep_solids"] += 1
        report["solids"].append(
            {
                "file": sat_path.name,
                "name": sat_path.stem,
                "entity_type": "SURFACE" if is_sheet_sat else "SAT_BODY",
                "format": "sat",
                "is_solid": res.is_solid,
                "is_valid_brep": res.is_valid_brep,
                "occt_faces": res.face_count,
                "occt_exact_volume_mm3": round(res.exact_volume_mm3, 3),
                "warnings": res.warnings,
            }
        )
        if res.shape is not None and res.is_valid_brep:
            step_p = out_dir / f"{sat_path.stem}.step"
            writer = STEPControl_Writer()
            writer.Transfer(res.shape, STEPControl_AsIs)
            if writer.Write(str(step_p)) == IFSelect_RetDone:
                report["step_files"].append(str(step_p))

    (out_dir / "occt_brep_verification_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report
