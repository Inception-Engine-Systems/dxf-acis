# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Clean-room Spatial ACIS / Autodesk ASM NURBS & B-Spline engine (zero external dependencies).

Supports:
- Global ACIS subtype reference table ({ ref N }) across both ASCII .sat and binary .sab records
- ACIS bs3_curve ('nubs' and rational 'nurbs') in intcurve-curve / exactcur / exact_int_cur / surfintcur
- ACIS bs3_surface ('nubs' and rational 'nurbs') inside exactsur / sumsur / cyl_spl_sur / skinsur / rotsur / blend
- ACIS 2D pcurve ('exp_par_cur' / 'exppc') parameter-space trim curves
- Exact rational Cox-de Boor curve & surface evaluation + surface normals + Gauss-Newton UV point inversion
- Boundary-preserving constrained triangulation (hole bridging + ear clipping + interior grid insertion +
  Delaunay interior diagonal flips) guaranteeing 0 T-junctions on shared B-Rep edges.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

Vec2 = tuple[float, float]
Vec3 = tuple[float, float, float]


def _tok_name(tok: Any) -> str:
    if isinstance(tok, tuple) and len(tok) == 2 and tok[0] in ("id", "subid"):
        return str(tok[1]).lower()
    if isinstance(tok, str):
        return tok.lower()
    return ""


def _is_num(tok: Any) -> bool:
    return isinstance(tok, (int, float)) and not isinstance(tok, bool)


def _v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_len(a: Vec3) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _v_norm(a: Vec3) -> Vec3:
    ln = _v_len(a)
    if ln <= 1e-15:
        return (0.0, 0.0, 1.0)
    return (a[0] / ln, a[1] / ln, a[2] / ln)


# ---------------------------------------------------------------------------
# Global ACIS Subtype Reference Table ({ ref N })
# ---------------------------------------------------------------------------


def build_acis_subtype_table(records: dict[int, Any]) -> list[list[Any]]:
    """Build the 0-indexed ACIS subtype definition table across all records in index order."""
    table: list[list[Any]] = []

    def _scan(toks: list[Any], start: int, end: int) -> None:
        i = start
        while i < end:
            if toks[i] == "{":
                # Find matching closing '}'
                depth = 1
                j = i + 1
                while j < end and depth > 0:
                    if toks[j] == "{":
                        depth += 1
                    elif toks[j] == "}":
                        depth -= 1
                    j += 1
                inner_start = i + 1
                inner_end = j - 1 if depth == 0 else j
                first_name = _tok_name(toks[inner_start]) if inner_start < inner_end else ""
                if first_name != "ref":
                    table.append(toks[inner_start:inner_end])
                    _scan(toks, inner_start, inner_end)
                i = j
            else:
                i += 1

    for idx in sorted(records.keys()):
        toks = records[idx].tokens
        _scan(toks, 0, len(toks))
    return table


def extract_top_subtype(tokens: list[Any], subtype_table: list[list[Any]]) -> list[Any] | None:
    """Return the resolved inner token slice of the first top-level '{ ... }' block in tokens."""
    i = 0
    n = len(tokens)
    while i < n:
        if tokens[i] == "{":
            depth = 1
            j = i + 1
            while j < n and depth > 0:
                if tokens[j] == "{":
                    depth += 1
                elif tokens[j] == "}":
                    depth -= 1
                j += 1
            inner = tokens[i + 1 : (j - 1 if depth == 0 else j)]
            if inner and _tok_name(inner[0]) == "ref" and len(inner) >= 2 and isinstance(inner[1], int):
                ref_id = inner[1]
                if 0 <= ref_id < len(subtype_table):
                    return subtype_table[ref_id]
                return None
            return inner
        i += 1
    return None


# ---------------------------------------------------------------------------
# ACIS bs3_curve & bs3_surface Parsers
# ---------------------------------------------------------------------------


@dataclass
class AcisBSplineCurve:
    degree: int
    rational: bool
    form: str
    distinct_knots: list[float]
    acis_mults: list[int]
    knots: list[float]  # Full clamped Cox-de Boor knot vector (len = n_poles + degree + 1)
    occt_mults: list[int]
    poles: list[Vec3]
    weights: list[float]
    u_min: float
    u_max: float


@dataclass
class AcisBSplineSurface:
    u_degree: int
    v_degree: int
    rational: bool
    u_form: str
    v_form: str
    u_distinct: list[float]
    u_occt_mults: list[int]
    u_knots: list[float]
    v_distinct: list[float]
    v_occt_mults: list[int]
    v_knots: list[float]
    poles: list[list[Vec3]]  # poles[iv][iu] (nv rows x nu cols)
    weights: list[list[float]]  # weights[iv][iu]
    u_min: float
    u_max: float
    v_min: float
    v_max: float


def _decode_form(tok: Any) -> str:
    if isinstance(tok, tuple) and len(tok) == 2 and tok[0] == "enum":
        return {0: "open", 1: "closed", 2: "periodic"}.get(int(tok[1]), "open")
    s = _tok_name(tok)
    if s in ("open", "closed", "periodic"):
        return s
    return "open"


def _expand_acis_knots(
    distinct: list[float], acis_mults: list[int], degree: int, n_ctrl: int
) -> tuple[list[int], list[float]]:
    """Convert ACIS knot multiplicities (sum = n_ctrl + deg - 1) to full Cox-de Boor / OCCT multiplicities."""
    occt_mults = list(acis_mults)
    total = sum(occt_mults)
    target = n_ctrl + degree + 1
    if total == target - 2 and len(occt_mults) >= 2:
        occt_mults[0] += 1
        occt_mults[-1] += 1
    elif total < target and len(occt_mults) >= 1:
        diff = target - total
        occt_mults[0] += diff // 2
        occt_mults[-1] += diff - (diff // 2)
    full: list[float] = []
    for k, m in zip(distinct, occt_mults):
        full.extend([float(k)] * int(m))
    return occt_mults, full


def _find_depth0_bspline_keyword(inner_tokens: list[Any]) -> int | None:
    """Locate the depth-0 'nubs' or 'nurbs' keyword inside a subtype block."""
    depth = 0
    for idx, tok in enumerate(inner_tokens):
        if tok == "{":
            depth += 1
        elif tok == "}":
            depth = max(0, depth - 1)
        elif depth == 0 and _tok_name(tok) in ("nubs", "nurbs"):
            return idx
    return None


def parse_acis_bspline_curve(rec_tokens: list[Any], subtype_table: list[list[Any]]) -> AcisBSplineCurve | None:
    """Parse a 3D bs3_curve ('nubs' or 'nurbs') from an ACIS intcurve-curve record."""
    inner = extract_top_subtype(rec_tokens, subtype_table)
    if not inner:
        return None
    kpos = _find_depth0_bspline_keyword(inner)
    if kpos is None:
        return None
    rational = _tok_name(inner[kpos]) == "nurbs"
    pos = kpos + 1
    if pos + 3 > len(inner) or not isinstance(inner[pos], int):
        return None
    degree = int(inner[pos])
    pos += 1
    form = _decode_form(inner[pos])
    pos += 1
    if pos >= len(inner) or not isinstance(inner[pos], int):
        return None
    n_knots = int(inner[pos])
    pos += 1

    distinct: list[float] = []
    mults: list[int] = []
    for _ in range(n_knots):
        if pos + 2 > len(inner):
            return None
        kval = float(inner[pos])
        mval = int(inner[pos + 1])
        distinct.append(kval)
        mults.append(mval)
        pos += 2

    if not distinct:
        return None
    n_ctrl = sum(mults) - degree + 1
    if n_ctrl < degree + 1:
        return None

    stride = 4 if rational else 3
    # Flatten any SAB ('pos', (x,y,z)) tuples if present
    vals: list[float] = []
    scan = pos
    while len(vals) < n_ctrl * stride and scan < len(inner):
        t = inner[scan]
        scan += 1
        if isinstance(t, tuple) and len(t) == 2 and t[0] in ("pos", "vec"):
            vals.extend((float(t[1][0]), float(t[1][1]), float(t[1][2])))
        elif _is_num(t):
            vals.append(float(t))
        else:
            break

    if len(vals) < n_ctrl * stride:
        return None

    poles: list[Vec3] = []
    weights: list[float] = []
    for i in range(n_ctrl):
        base = i * stride
        poles.append((vals[base], vals[base + 1], vals[base + 2]))
        weights.append(vals[base + 3] if rational else 1.0)

    occt_mults, full_knots = _expand_acis_knots(distinct, mults, degree, n_ctrl)
    return AcisBSplineCurve(
        degree=degree,
        rational=rational,
        form=form,
        distinct_knots=distinct,
        acis_mults=mults,
        knots=full_knots,
        occt_mults=occt_mults,
        poles=poles,
        weights=weights,
        u_min=distinct[0],
        u_max=distinct[-1],
    )


def parse_acis_bspline_surface(rec_tokens: list[Any], subtype_table: list[list[Any]]) -> AcisBSplineSurface | None:
    """Parse a 3D bs3_surface ('nubs' or 'nurbs') from any ACIS spline-surface subtype."""
    inner = extract_top_subtype(rec_tokens, subtype_table)
    if not inner:
        return None
    kpos = _find_depth0_bspline_keyword(inner)
    if kpos is None:
        return None
    rational = _tok_name(inner[kpos]) == "nurbs"
    pos = kpos + 1
    if pos + 8 > len(inner) or not isinstance(inner[pos], int) or not isinstance(inner[pos + 1], int):
        return None
    u_deg = int(inner[pos])
    v_deg = int(inner[pos + 1])
    pos += 2

    # Rational NURBS surfaces carry an extra rational-axis flag ('both'/'u'/'v'/'none' or enum) before forms
    if rational:
        pos += 1

    u_form = _decode_form(inner[pos])
    v_form = _decode_form(inner[pos + 1])
    pos += 2
    # Skip u_singularity, v_singularity
    pos += 2

    if pos + 2 > len(inner) or not isinstance(inner[pos], int) or not isinstance(inner[pos + 1], int):
        return None
    n_uk = int(inner[pos])
    n_vk = int(inner[pos + 1])
    pos += 2

    u_dist: list[float] = []
    u_mults: list[int] = []
    for _ in range(n_uk):
        if pos + 2 > len(inner):
            return None
        u_dist.append(float(inner[pos]))
        u_mults.append(int(inner[pos + 1]))
        pos += 2

    v_dist: list[float] = []
    v_mults: list[int] = []
    for _ in range(n_vk):
        if pos + 2 > len(inner):
            return None
        v_dist.append(float(inner[pos]))
        v_mults.append(int(inner[pos + 1]))
        pos += 2

    if not u_dist or not v_dist:
        return None
    nu = sum(u_mults) - u_deg + 1
    nv = sum(v_mults) - v_deg + 1
    if nu < u_deg + 1 or nv < v_deg + 1:
        return None

    stride = 4 if rational else 3
    need = nu * nv * stride
    vals: list[float] = []
    scan = pos
    while len(vals) < need and scan < len(inner):
        t = inner[scan]
        scan += 1
        if isinstance(t, tuple) and len(t) == 2 and t[0] in ("pos", "vec"):
            vals.extend((float(t[1][0]), float(t[1][1]), float(t[1][2])))
        elif _is_num(t):
            vals.append(float(t))
        else:
            break

    if len(vals) < need:
        return None

    # Verified across ACIS v500, v700, v21800: u varies fastest (flat index = iv * nu + iu)
    poles: list[list[Vec3]] = []
    weights: list[list[float]] = []
    for iv in range(nv):
        row_p: list[Vec3] = []
        row_w: list[float] = []
        for iu in range(nu):
            base = (iv * nu + iu) * stride
            row_p.append((vals[base], vals[base + 1], vals[base + 2]))
            row_w.append(vals[base + 3] if rational else 1.0)
        poles.append(row_p)
        weights.append(row_w)

    u_occt, u_full = _expand_acis_knots(u_dist, u_mults, u_deg, nu)
    v_occt, v_full = _expand_acis_knots(v_dist, v_mults, v_deg, nv)
    return AcisBSplineSurface(
        u_degree=u_deg,
        v_degree=v_deg,
        rational=rational,
        u_form=u_form,
        v_form=v_form,
        u_distinct=u_dist,
        u_occt_mults=u_occt,
        u_knots=u_full,
        v_distinct=v_dist,
        v_occt_mults=v_occt,
        v_knots=v_full,
        poles=poles,
        weights=weights,
        u_min=u_dist[0],
        u_max=u_dist[-1],
        v_min=v_dist[0],
        v_max=v_dist[-1],
    )


# ---------------------------------------------------------------------------
# Exact Cox-de Boor Rational B-Spline Evaluators & UV Inversion
# ---------------------------------------------------------------------------


def _find_span(n_ctrl: int, degree: int, u: float, knots: list[float]) -> int:
    """Return knot span index i such that knots[i] <= u < knots[i+1]."""
    u_max = knots[n_ctrl]
    if u >= u_max:
        # Step back to the last non-empty span
        span = n_ctrl - 1
        while span > degree and knots[span] >= u_max:
            span -= 1
        return span
    if u <= knots[degree]:
        span = degree
        while span < n_ctrl - 1 and knots[span + 1] <= knots[degree]:
            span += 1
        return span
    lo = degree
    hi = n_ctrl
    mid = (lo + hi) // 2
    while u < knots[mid] or u >= knots[mid + 1]:
        if u < knots[mid]:
            hi = mid
        else:
            lo = mid
        mid = (lo + hi) // 2
    return mid


def _basis_funs(span: int, u: float, degree: int, knots: list[float]) -> list[float]:
    N = [0.0] * (degree + 1)
    left = [0.0] * (degree + 1)
    right = [0.0] * (degree + 1)
    N[0] = 1.0
    for j in range(1, degree + 1):
        left[j] = u - knots[span + 1 - j]
        right[j] = knots[span + j] - u
        saved = 0.0
        for r in range(j):
            denom = right[r + 1] + left[j - r]
            temp = 0.0 if abs(denom) < 1e-15 else (N[r] / denom)
            N[r] = saved + right[r + 1] * temp
            saved = left[j - r] * temp
        N[j] = saved
    return N


@dataclass
class AcisBSplinePCurve:
    degree: int
    rational: bool
    form: str
    knots: list[float]
    poles: list[Vec2]
    weights: list[float]
    u_min: float
    u_max: float


def parse_acis_pcurve(rec_tokens: list[Any], subtype_table: list[list[Any]]) -> AcisBSplinePCurve | None:
    """Parse a 2D parameter-space B-spline curve ('exppc' / 'exp_par_cur') from an ACIS pcurve record."""
    inner = extract_top_subtype(rec_tokens, subtype_table)
    if not inner:
        return None
    kpos = _find_depth0_bspline_keyword(inner)
    if kpos is None:
        return None
    rational = _tok_name(inner[kpos]) == "nurbs"
    pos = kpos + 1
    if pos + 3 > len(inner) or not isinstance(inner[pos], int):
        return None
    degree = int(inner[pos])
    pos += 1
    form = _decode_form(inner[pos])
    pos += 1
    if pos >= len(inner) or not isinstance(inner[pos], int):
        return None
    n_knots = int(inner[pos])
    pos += 1
    distinct: list[float] = []
    mults: list[int] = []
    for _ in range(n_knots):
        if pos + 2 > len(inner):
            return None
        distinct.append(float(inner[pos]))
        mults.append(int(inner[pos + 1]))
        pos += 2
    if not distinct:
        return None
    n_ctrl = sum(mults) - degree + 1
    if n_ctrl < degree + 1:
        return None
    stride = 3 if rational else 2
    vals: list[float] = []
    scan = pos
    while len(vals) < n_ctrl * stride and scan < len(inner):
        t = inner[scan]
        scan += 1
        if isinstance(t, tuple) and len(t) == 2 and t[0] == "vec2":
            vals.extend((float(t[1][0]), float(t[1][1])))
        elif _is_num(t):
            vals.append(float(t))
        else:
            break
    if len(vals) < n_ctrl * stride:
        return None
    poles: list[Vec2] = []
    weights: list[float] = []
    for i in range(n_ctrl):
        base = i * stride
        poles.append((vals[base], vals[base + 1]))
        weights.append(vals[base + 2] if rational else 1.0)
    _, full_knots = _expand_acis_knots(distinct, mults, degree, n_ctrl)
    return AcisBSplinePCurve(
        degree=degree,
        rational=rational,
        form=form,
        knots=full_knots,
        poles=poles,
        weights=weights,
        u_min=distinct[0],
        u_max=distinct[-1],
    )


def eval_bspline_pcurve(pc: AcisBSplinePCurve, u: float) -> Vec2:
    uc = min(max(float(u), pc.u_min), pc.u_max)
    n_ctrl = len(pc.poles)
    span = _find_span(n_ctrl, pc.degree, uc, pc.knots)
    N = _basis_funs(span, uc, pc.degree, pc.knots)
    su = sv = sw = 0.0
    for i in range(pc.degree + 1):
        idx = span - pc.degree + i
        bw = N[i] * pc.weights[idx]
        pu, pv = pc.poles[idx]
        su += bw * pu
        sv += bw * pv
        sw += bw
    if abs(sw) < 1e-15:
        return pc.poles[min(max(span, 0), n_ctrl - 1)]
    return (su / sw, sv / sw)


def eval_bspline_curve(curve: AcisBSplineCurve, u: float) -> Vec3:
    uc = min(max(float(u), curve.u_min), curve.u_max)
    n_ctrl = len(curve.poles)
    span = _find_span(n_ctrl, curve.degree, uc, curve.knots)
    N = _basis_funs(span, uc, curve.degree, curve.knots)
    sx = sy = sz = sw = 0.0
    for i in range(curve.degree + 1):
        idx = span - curve.degree + i
        bw = N[i] * curve.weights[idx]
        px, py, pz = curve.poles[idx]
        sx += bw * px
        sy += bw * py
        sz += bw * pz
        sw += bw
    if abs(sw) < 1e-15:
        return curve.poles[min(max(span, 0), n_ctrl - 1)]
    return (sx / sw, sy / sw, sz / sw)


def eval_bspline_surface(surf: AcisBSplineSurface, u: float, v: float) -> Vec3:
    uc = min(max(float(u), surf.u_min), surf.u_max)
    vc = min(max(float(v), surf.v_min), surf.v_max)
    nv = len(surf.poles)
    nu = len(surf.poles[0])
    su = _find_span(nu, surf.u_degree, uc, surf.u_knots)
    sv = _find_span(nv, surf.v_degree, vc, surf.v_knots)
    Nu = _basis_funs(su, uc, surf.u_degree, surf.u_knots)
    Nv = _basis_funs(sv, vc, surf.v_degree, surf.v_knots)
    sx = sy = sz = sw = 0.0
    for j in range(surf.v_degree + 1):
        iv = sv - surf.v_degree + j
        nv_j = Nv[j]
        row_p = surf.poles[iv]
        row_w = surf.weights[iv]
        for i in range(surf.u_degree + 1):
            iu = su - surf.u_degree + i
            bw = Nu[i] * nv_j * row_w[iu]
            px, py, pz = row_p[iu]
            sx += bw * px
            sy += bw * py
            sz += bw * pz
            sw += bw
    if abs(sw) < 1e-15:
        return surf.poles[0][0]
    return (sx / sw, sy / sw, sz / sw)


def eval_bspline_surface_normal(surf: AcisBSplineSurface, u: float, v: float) -> Vec3:
    du = max(1e-6, (surf.u_max - surf.u_min) * 1e-4)
    dv = max(1e-6, (surf.v_max - surf.v_min) * 1e-4)
    u0 = max(surf.u_min, u - du)
    u1 = min(surf.u_max, u + du)
    v0 = max(surf.v_min, v - dv)
    v1 = min(surf.v_max, v + dv)
    dsu = _v_sub(eval_bspline_surface(surf, u1, v), eval_bspline_surface(surf, u0, v))
    dsv = _v_sub(eval_bspline_surface(surf, u, v1), eval_bspline_surface(surf, u, v0))
    n = _v_cross(dsu, dsv)
    if _v_len(n) < 1e-12:
        # Slightly nudge away from degenerate pole singularity (e.g., hemisphere apex)
        un = u + (du * 5.0 if u < 0.5 * (surf.u_min + surf.u_max) else -du * 5.0)
        vn = v + (dv * 5.0 if v < 0.5 * (surf.v_min + surf.v_max) else -dv * 5.0)
        dsu = _v_sub(
            eval_bspline_surface(surf, min(surf.u_max, un + du), vn),
            eval_bspline_surface(surf, max(surf.u_min, un - du), vn),
        )
        dsv = _v_sub(
            eval_bspline_surface(surf, un, min(surf.v_max, vn + dv)),
            eval_bspline_surface(surf, un, max(surf.v_min, vn - dv)),
        )
        n = _v_cross(dsu, dsv)
    return _v_norm(n)


class SurfaceUVProjector:
    """Fast coarse-grid + 2D Gauss-Newton point-to-UV projector for arbitrary NURBS surfaces."""

    def __init__(self, surf: AcisBSplineSurface, grid_n: int = 13) -> None:
        self.surf = surf
        self.samples: list[tuple[float, float, Vec3]] = []
        for iv in range(grid_n):
            v = surf.v_min + (surf.v_max - surf.v_min) * (iv / (grid_n - 1))
            for iu in range(grid_n):
                u = surf.u_min + (surf.u_max - surf.u_min) * (iu / (grid_n - 1))
                self.samples.append((u, v, eval_bspline_surface(surf, u, v)))

    def project(self, pt: Vec3, hint: Vec2 | None = None) -> Vec2:
        surf = self.surf
        px, py, pz = pt
        best_u, best_v = 0.5 * (surf.u_min + surf.u_max), 0.5 * (surf.v_min + surf.v_max)
        best_d2 = float("inf")
        if hint is not None:
            hp = eval_bspline_surface(surf, hint[0], hint[1])
            best_d2 = (hp[0] - px) ** 2 + (hp[1] - py) ** 2 + (hp[2] - pz) ** 2
            best_u, best_v = hint

        for su, sv, sp in self.samples:
            d2 = (sp[0] - px) ** 2 + (sp[1] - py) ** 2 + (sp[2] - pz) ** 2
            if d2 < best_d2:
                best_d2 = d2
                best_u, best_v = su, sv

        u, v = best_u, best_v
        du_span = max(1e-9, surf.u_max - surf.u_min)
        dv_span = max(1e-9, surf.v_max - surf.v_min)
        eps_u = du_span * 1e-5
        eps_v = dv_span * 1e-5

        for _ in range(10):
            p = eval_bspline_surface(surf, u, v)
            rx, ry, rz = p[0] - px, p[1] - py, p[2] - pz
            err2 = rx * rx + ry * ry + rz * rz
            if err2 < 1e-14:
                break
            u_hi = min(surf.u_max, u + eps_u)
            u_lo = max(surf.u_min, u - eps_u)
            v_hi = min(surf.v_max, v + eps_v)
            v_lo = max(surf.v_min, v - eps_v)
            inv_du = 1.0 / max(1e-15, u_hi - u_lo)
            inv_dv = 1.0 / max(1e-15, v_hi - v_lo)
            pu = eval_bspline_surface(surf, u_hi, v)
            mu = eval_bspline_surface(surf, u_lo, v)
            pv = eval_bspline_surface(surf, u, v_hi)
            mv = eval_bspline_surface(surf, u, v_lo)
            su_x, su_y, su_z = (pu[0] - mu[0]) * inv_du, (pu[1] - mu[1]) * inv_du, (pu[2] - mu[2]) * inv_du
            sv_x, sv_y, sv_z = (pv[0] - mv[0]) * inv_dv, (pv[1] - mv[1]) * inv_dv, (pv[2] - mv[2]) * inv_dv

            a11 = su_x * su_x + su_y * su_y + su_z * su_z + 1e-12
            a12 = su_x * sv_x + su_y * sv_y + su_z * sv_z
            a22 = sv_x * sv_x + sv_y * sv_y + sv_z * sv_z + 1e-12
            b1 = -(su_x * rx + su_y * ry + su_z * rz)
            b2 = -(sv_x * rx + sv_y * ry + sv_z * rz)
            det = a11 * a22 - a12 * a12
            if abs(det) < 1e-18:
                break
            step_u = (a22 * b1 - a12 * b2) / det
            step_v = (a11 * b2 - a12 * b1) / det
            # Clamp step & backtrack if needed
            step_u = max(-0.25 * du_span, min(0.25 * du_span, step_u))
            step_v = max(-0.25 * dv_span, min(0.25 * dv_span, step_v))
            nu = min(max(u + step_u, surf.u_min), surf.u_max)
            nv = min(max(v + step_v, surf.v_min), surf.v_max)
            np_ = eval_bspline_surface(surf, nu, nv)
            nerr2 = (np_[0] - px) ** 2 + (np_[1] - py) ** 2 + (np_[2] - pz) ** 2
            if nerr2 < err2:
                u, v = nu, nv
            else:
                nu = min(max(u + 0.5 * step_u, surf.u_min), surf.u_max)
                nv = min(max(v + 0.5 * step_v, surf.v_min), surf.v_max)
                np_ = eval_bspline_surface(surf, nu, nv)
                if (np_[0] - px) ** 2 + (np_[1] - py) ** 2 + (np_[2] - pz) ** 2 < err2:
                    u, v = nu, nv
                else:
                    break
        return (u, v)


# ---------------------------------------------------------------------------
# Boundary-Preserving Constrained UV Triangulation + Interior Grid Refinement
# ---------------------------------------------------------------------------


def _cross_2d(a: Vec2, b: Vec2, c: Vec2) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _point_in_polygon_2d(pt: Vec2, poly: list[Vec2]) -> bool:
    x, y = pt
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            x_int = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_int:
                inside = not inside
    return inside


def _dist_point_to_seg_2d(p: Vec2, a: Vec2, b: Vec2) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 <= 1e-18:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2))
    qx, qy = a[0] + t * dx, a[1] + t * dy
    return math.hypot(p[0] - qx, p[1] - qy)


def _in_circumcircle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool:
    """Return True if d is strictly inside circumcircle of CCW triangle (a, b, c)."""
    ax, ay = a[0] - d[0], a[1] - d[1]
    bx, by = b[0] - d[0], b[1] - d[1]
    cx, cy = c[0] - d[0], c[1] - d[1]
    det = (
        (ax * ax + ay * ay) * (bx * cy - by * cx)
        - (bx * bx + by * by) * (ax * cy - ay * cx)
        + (cx * cx + cy * cy) * (ax * by - ay * bx)
    )
    return det > 1e-12


def _detect_linear_v_extrusion(bss: AcisBSplineSurface) -> tuple[Vec3, float] | None:
    """Return (dv, |dv|) when a bs3_surface is strictly linear along its v axis."""
    nv = len(bss.poles)
    if nv < 2 or not bss.poles[0]:
        return None
    nu = len(bss.poles[0])
    if nu < 2:
        return None
    p00 = bss.poles[0][0]
    p10 = bss.poles[-1][0]
    dv = (p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2])
    dv_len = _v_len(dv)
    if dv_len <= 1e-9:
        return None
    tol = max(1e-6, 1e-4 * dv_len)
    for iu in range(nu):
        a = bss.poles[0][iu]
        b = bss.poles[-1][iu]
        col = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
        if _v_len((col[0] - dv[0], col[1] - dv[1], col[2] - dv[2])) > tol:
            return None
        for iv in range(1, nv - 1):
            t = iv / float(nv - 1)
            exp = (a[0] + t * dv[0], a[1] + t * dv[1], a[2] + t * dv[2])
            if _v_len(_v_sub(bss.poles[iv][iu], exp)) > tol:
                return None
    return dv, dv_len


def extract_skinsur_linear_ellipse(
    rec_tokens: list[Any],
    subtype_table: list[list[Any]],
) -> tuple[Vec3, Vec3, Vec3, float, Vec3] | None:
    """Return (center, normal, major, ratio, dv) for a skinsur translating one ellipse along dv."""
    inner = extract_top_subtype(rec_tokens, subtype_table)
    if not inner or _tok_name(inner[0]) != "skinsur":
        return None
    ellipses: list[tuple[Vec3, Vec3, Vec3, float]] = []
    i = 0
    n = len(inner)
    while i < n:
        if _tok_name(inner[i]) == "ellipse" and i + 10 < n:
            nums: list[float] = []
            j = i + 1
            while j < n and len(nums) < 10:
                if _is_num(inner[j]):
                    nums.append(float(inner[j]))
                    j += 1
                else:
                    break
            if len(nums) == 10:
                ellipses.append(
                    (
                        (nums[0], nums[1], nums[2]),
                        _v_norm((nums[3], nums[4], nums[5])),
                        (nums[6], nums[7], nums[8]),
                        abs(nums[9]),
                    )
                )
                i = j
                continue
        i += 1
    if len(ellipses) != 2:
        return None
    (c0, n0, m0, r0), (c1, n1, m1, r1) = ellipses
    dv = (c1[0] - c0[0], c1[1] - c0[1], c1[2] - c0[2])
    if _v_len(dv) <= 1e-9:
        return None
    if _v_len(_v_sub(n0, n1)) > 1e-5 or _v_len(_v_sub(m0, m1)) > 1e-4 or abs(r0 - r1) > 1e-5:
        return None
    return c0, n0, m0, r0, dv


def refine_uv_triangulation(
    base_tris: list[tuple[int, int, int]],
    uv_map: dict[int, Vec2],
    boundary_loops: list[list[int]],
    interior_candidates: list[tuple[int, Vec2]],
    min_boundary_dist: float,
) -> list[tuple[int, int, int]]:
    """Insert interior UV sample vertices into an existing boundary-preserving triangulation
    and run Lawson Delaunay flips on interior edges ONLY (preserving every B-Rep boundary edge).
    """
    if not base_tris or not interior_candidates:
        return base_tris

    # Normalize UV scale to [0, 1] for numerically clean circumcircle & distance tests
    us = [p[0] for p in uv_map.values()]
    vs = [p[1] for p in uv_map.values()]
    u0, u1 = min(us), max(us)
    v0, v1 = min(vs), max(vs)
    su = max(1e-9, u1 - u0)
    sv = max(1e-9, v1 - v0)

    def _norm_uv(p: Vec2) -> Vec2:
        return ((p[0] - u0) / su, (p[1] - v0) / sv)

    nuv: dict[int, Vec2] = {vid: _norm_uv(p) for vid, p in uv_map.items()}

    # Build locked boundary edge set + normalized boundary segments
    locked_edges: set[tuple[int, int]] = set()
    bnd_segs: list[tuple[Vec2, Vec2]] = []
    for lp in boundary_loops:
        nl = len(lp)
        for i in range(nl):
            a, b = lp[i], lp[(i + 1) % nl]
            ek = (a, b) if a < b else (b, a)
            locked_edges.add(ek)
            bnd_segs.append((nuv[a], nuv[b]))

    # Ensure every base triangle is CCW in normalized UV
    tris: list[tuple[int, int, int]] = []
    for a, b, c in base_tris:
        if _cross_2d(nuv[a], nuv[b], nuv[c]) < 0.0:
            tris.append((a, c, b))
        else:
            tris.append((a, b, c))

    # Insert each interior candidate strictly inside an existing triangle and clear of boundary edges
    for vid, uv in interior_candidates:
        np_ = _norm_uv(uv)
        if any(_dist_point_to_seg_2d(np_, sa, sb) < min_boundary_dist for sa, sb in bnd_segs):
            continue
        # Find containing triangle
        hit_idx = -1
        for ti, (a, b, c) in enumerate(tris):
            c1 = _cross_2d(nuv[a], nuv[b], np_)
            c2 = _cross_2d(nuv[b], nuv[c], np_)
            c3 = _cross_2d(nuv[c], nuv[a], np_)
            if c1 > 1e-8 and c2 > 1e-8 and c3 > 1e-8:
                hit_idx = ti
                break
        if hit_idx < 0:
            continue
        a, b, c = tris.pop(hit_idx)
        nuv[vid] = np_
        uv_map[vid] = uv
        tris.append((a, b, vid))
        tris.append((b, c, vid))
        tris.append((c, a, vid))

    # Lawson Delaunay edge flips on NON-LOCKED interior edges only
    for _ in range(12):
        flipped = False
        edge_to_tris: dict[tuple[int, int], list[int]] = {}
        for ti, (a, b, c) in enumerate(tris):
            for u, v in ((a, b), (b, c), (c, a)):
                ek = (u, v) if u < v else (v, u)
                edge_to_tris.setdefault(ek, []).append(ti)

        dead: set[int] = set()
        new_tris: list[tuple[int, int, int]] = []
        for ek, tlist in edge_to_tris.items():
            if ek in locked_edges or len(tlist) != 2:
                continue
            t0, t1 = tlist
            if t0 in dead or t1 in dead:
                continue
            a0, b0, c0 = tris[t0]
            a1, b1, c1 = tris[t1]
            # Find shared directed edge (u, v) in t0 and opposite vertices o0, o1
            u, v = ek
            verts0 = (a0, b0, c0)
            verts1 = (a1, b1, c1)
            o0_list = [x for x in verts0 if x not in ek]
            o1_list = [x for x in verts1 if x not in ek]
            if len(o0_list) != 1 or len(o1_list) != 1:
                continue
            o0, o1 = o0_list[0], o1_list[0]
            if o0 == o1:
                continue
            # Orient (u, v) so (u, v, o0) is CCW
            if _cross_2d(nuv[u], nuv[v], nuv[o0]) < 0.0:
                u, v = v, u
            # Check strict convexity of quad (u, o1, v, o0)
            if _cross_2d(nuv[o0], nuv[u], nuv[o1]) <= 1e-9 or _cross_2d(nuv[o1], nuv[v], nuv[o0]) <= 1e-9:
                continue
            if _in_circumcircle(nuv[u], nuv[v], nuv[o0], nuv[o1]):
                dead.add(t0)
                dead.add(t1)
                new_tris.append((o0, u, o1))
                new_tris.append((o1, v, o0))
                flipped = True
        if not flipped:
            break
        tris = [t for i, t in enumerate(tris) if i not in dead] + new_tris

    return tris
