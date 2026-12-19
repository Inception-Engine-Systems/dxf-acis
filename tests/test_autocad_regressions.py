# SPDX-License-Identifier: LGPL-2.1-or-later
"""Exact B-Rep volumes and centroids checked against AutoCAD MASSPROP on an AutoCAD-authored fixture.

The fixture and its reference values are described in tests/fixtures/regressions/MANIFEST.json.
AutoCAD reports in drawing units; dxf-acis scales by the ACIS header unit (25.4 for this file),
so references are scaled by that unit before comparing.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import pytest

from dxf_acis import load_acis_models, tessellate_acis_model

REGRESSIONS_DIR = Path(__file__).resolve().parent / "fixtures" / "regressions"
FIXTURE = REGRESSIONS_DIR / "autocad_regressions.dxf"
MANIFEST = json.loads((REGRESSIONS_DIR / "MANIFEST.json").read_text(encoding="utf-8"))["fixtures"][0]
REFERENCE = {row["handle"]: row for row in MANIFEST["reference"]["solids"]}


def _has_ocp() -> bool:
    try:
        import OCP.BRepGProp  # type: ignore  # noqa: F401
    except ImportError:
        return False
    return True


requires_ocp = pytest.mark.skipif(not _has_ocp(), reason="OpenCASCADE (OCP) not installed")


def load_solids() -> dict[str, Any]:
    models = load_acis_models(FIXTURE, include_blocks=True, resolve_inserts=False)
    return {lm.handle.upper(): lm for lm in models if lm.entity_type == "3DSOLID"}


def occt_volume_centroid(lm: Any) -> tuple[float, tuple[float, float, float], Any]:
    """Volume and centroid of the exact B-Rep, converted back to drawing units."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    from dxf_acis.occt_brep import build_occt_shape_from_model

    res = build_occt_shape_from_model(lm.model, lm.name, lm.entity_type)
    assert res.shape is not None, res.warnings
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(res.shape, props)
    unit = float(lm.model.header.units_scale_mm or 1.0)
    c = props.CentreOfMass()
    return props.Mass() / unit**3, (c.X() / unit, c.Y() / unit, c.Z() / unit), res


def assert_matches_autocad(handle: str, volume: float, centroid: tuple[float, float, float]) -> None:
    ref = REFERENCE[handle]
    assert volume == pytest.approx(ref["volume"], rel=1e-6), f"{ref['layer']} volume"
    assert centroid == pytest.approx(tuple(ref["centroid"]), abs=1e-4), f"{ref['layer']} centroid"


def test_fixture_matches_manifest() -> None:
    data = FIXTURE.read_bytes()
    assert len(data) == MANIFEST["file_size_bytes"]
    assert hashlib.sha256(data).hexdigest() == MANIFEST["sha256"]


def test_fixture_has_all_reference_solids() -> None:
    solids = load_solids()
    assert set(solids) == set(REFERENCE)
    assert {lm.model.header.units_scale_mm for lm in solids.values()} == {MANIFEST["acis_header_units_mm"]}


@requires_ocp
@pytest.mark.parametrize("handle", ["26E", "281", "2AB", "2AE"])
def test_occt_matches_autocad(handle: str) -> None:
    volume, centroid, res = occt_volume_centroid(load_solids()[handle])
    assert res.is_solid and res.is_valid_brep
    assert_matches_autocad(handle, volume, centroid)


@requires_ocp
def test_occt_keeps_bodies_touching_at_a_vertex() -> None:
    """Two unioned boxes that share one vertex sew into two shells; both must be kept (was: half the volume)."""
    volume, centroid, res = occt_volume_centroid(load_solids()["277"])
    assert res.is_solid and res.is_valid_brep
    assert_matches_autocad("277", volume, centroid)


@requires_ocp
@pytest.mark.parametrize("handle", ["25D", "2B3", "2B7"])
def test_occt_sliced_sphere_keeps_the_material_side(handle: str) -> None:
    """Spheres cut by a tilted plane: a cap through the centre and both pieces of an off-centre cut.

    The trimmed sphere face used to be built on the other side of the cutting circle: the centred half came out
    mirrored, and the off-centre cap and remainder swapped volumes (42.47 <-> 225.61).
    """
    volume, centroid, res = occt_volume_centroid(load_solids()[handle])
    assert res.is_solid and res.is_valid_brep
    assert_matches_autocad(handle, volume, centroid)


@requires_ocp
def test_occt_mitred_sweep_uses_exact_cylinders() -> None:
    """A circle swept along a 3D polyline with sharp corners: each leg is a cylinder cut by tilted mitre planes.

    The legs used to be ruled lofts between the two (non-parallel) rings, which is 0.005 % short of the true
    cylinder and enough to break exact volume checks.
    """
    volume, centroid, res = occt_volume_centroid(load_solids()["269"])
    assert res.is_solid and res.is_valid_brep
    assert_matches_autocad("269", volume, centroid)


def _make_arcs_tolerant(lm: Any, gap: float, tol: float) -> int:
    """Turn the open arcs of a solid into ACIS tolerant edges whose curves miss their vertices by `gap`.

    This is the topology AutoCAD writes for tedge/tvertex records (seen with tolerances of ~3e-4 to 7e-4 drawing
    units on survey-scale parcel solids): the plain record plus a trailing tolerance. AutoCAD will not produce
    one on demand, so the fixture's arc extrusion is converted in memory.
    """
    records = lm.model.records
    curves = set()
    for rid, rec in records.items():
        if rec.entity_type != "ellipse-curve":
            continue
        for i, tok in enumerate(rec.tokens):
            if isinstance(tok, tuple) and tok[0] == "pos":
                x, y, z = tok[1]
                rec.tokens[i] = ("pos", (x + gap, y, z))
                curves.add(rid)
                break
    edges = 0
    for rec in records.values():
        refs = {t[1] for t in rec.tokens if isinstance(t, tuple) and t[0] == "ref"}
        if rec.entity_type != "edge" or not refs & curves:
            continue
        rec.entity_type = "tedge-edge"
        rec.tokens.extend([tol, 22300])
        edges += 1
        for vid in refs:
            if vid in records and records[vid].entity_type == "vertex":
                records[vid].entity_type = "tvertex-vertex"
                records[vid].tokens.extend([-1.0, -1.0, tol])
    return edges


@requires_ocp
def test_occt_closes_loops_with_acis_tolerant_edges() -> None:
    """Faces bounded by tolerant edges used to be dropped silently, leaving an open shell (200 instead of 631.9)."""
    lm = load_solids()["2AE"]
    assert _make_arcs_tolerant(lm, gap=3e-4, tol=5e-4) == 4
    volume, centroid, res = occt_volume_centroid(lm)
    assert res.is_solid and res.is_valid_brep
    assert volume == pytest.approx(REFERENCE["2AE"]["volume"], rel=1e-4)
    assert centroid == pytest.approx(tuple(REFERENCE["2AE"]["centroid"]), abs=1e-3)
    assert any("joined within ACIS tolerance" in w for w in res.warnings)


@requires_ocp
def test_occt_reports_skipped_faces() -> None:
    """A face that cannot be rebuilt must leave a warning instead of silently opening the shell."""
    lm = load_solids()["2AE"]
    _make_arcs_tolerant(lm, gap=3e-4, tol=0.0)  # tolerance too small to close the gaps
    _, _, res = occt_volume_centroid(lm)
    assert not res.is_solid
    assert any("skipped" in w for w in res.warnings)


# AutoCAD 2027 MASSPROP of tests/fixtures/aspose_conic_pyramid.dxf (ACIS header unit 25.4), by handle.
ASPOSE_AUTOCAD_VOLUMES = {
    "384": 4.77762875e07,
    "38C": 5.83250404e07,
    "3DA": 3.78992809e07,
    "3E6": 2.32133096e07,
    "3F2": 1.42122303e07,
    "3FE": 7895683.52272103,
    "40A": 3947841.76136052,
    "416": 9376124.18323121,
    "427": 6415242.86221082,
}


def test_mesh_header_units_can_be_ignored() -> None:
    """apply_header_units=False keeps ACIS coordinates in drawing units, as AutoCAD does; the default is unchanged."""
    lm = load_solids()["26E"]
    scaled = tessellate_acis_model(lm.model, angular_segments=8)
    raw = tessellate_acis_model(lm.model, angular_segments=8, apply_header_units=False)
    assert raw.diagnostics.signed_volume_mm3 == pytest.approx(REFERENCE["26E"]["volume"], rel=1e-9)
    assert scaled.diagnostics.signed_volume_mm3 == pytest.approx(REFERENCE["26E"]["volume"] * 25.4**3, rel=1e-9)


@requires_ocp
def test_occt_drawing_units_match_autocad_on_public_fixture() -> None:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    from dxf_acis.occt_brep import dxf_to_occt_shapes

    shapes = dxf_to_occt_shapes(
        Path(__file__).resolve().parent / "fixtures" / "aspose_conic_pyramid.dxf",
        include_blocks=False,
        apply_header_units=False,
    )
    volumes = {}
    for res in shapes:
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(res.shape, props)
        volumes[res.name.rsplit("_", 1)[-1].upper()] = props.Mass()
    assert volumes == pytest.approx(ASPOSE_AUTOCAD_VOLUMES, rel=1e-6)
