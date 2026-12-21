# SPDX-License-Identifier: LGPL-2.1-or-later
"""Regression tests for Issue #6 AutoCAD MASSPROP outliers and sliced-sphere meshes."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from dxf_acis import load_acis_models, tessellate_acis_model

TESTS_DIR = Path(__file__).resolve().parent
FIXTURES_DIR = TESTS_DIR / "fixtures"
REGRESSIONS_DIR = FIXTURES_DIR / "regressions"
REGRESSIONS_DXF = REGRESSIONS_DIR / "autocad_regressions.dxf"
MANIFEST = json.loads((REGRESSIONS_DIR / "MANIFEST.json").read_text(encoding="utf-8"))["fixtures"][0]
REFERENCE = {row["handle"]: row for row in MANIFEST["reference"]["solids"]}


def _has_ocp() -> bool:
    try:
        import OCP.BRepGProp  # type: ignore  # noqa: F401
    except ImportError:
        return False
    return True


requires_ocp = pytest.mark.skipif(not _has_ocp(), reason="OpenCASCADE (OCP) not installed")


def _load_regression_solid(handle: str) -> Any:
    models = load_acis_models(REGRESSIONS_DXF, include_blocks=True, resolve_inserts=False)
    for lm in models:
        if lm.entity_type == "3DSOLID" and lm.handle.upper() == handle:
            return lm
    raise KeyError(f"Solid handle {handle} not found in {REGRESSIONS_DXF}")


def test_rosetta_nurbs_extrude_mesh_filters_open_sheet_siblings() -> None:
    lm = load_acis_models(FIXTURES_DIR / "rosetta_nurbs.from_conversion.extrude.sat")[0]
    mesh = tessellate_acis_model(lm.model, angular_segments=64, entity_type=lm.entity_type, apply_header_units=False)
    d = mesh.diagnostics
    assert d.is_watertight_manifold
    assert d.boundary_edges == 0
    assert d.non_manifold_edges == 0
    assert d.signed_volume_mm3 == pytest.approx(6056.0781, rel=1e-6)
    assert mesh.warnings == []


@requires_ocp
def test_rosetta_nurbs_extrude_occt_matches_autocad() -> None:
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    from dxf_acis.occt_brep import build_occt_shape_from_model

    lm = load_acis_models(FIXTURES_DIR / "rosetta_nurbs.from_conversion.extrude.sat")[0]
    res = build_occt_shape_from_model(lm.model, lm.name, lm.entity_type, apply_header_units=False)
    assert res.is_solid and res.is_valid_brep
    assert res.face_count == 6
    assert res.exact_volume_mm3 == pytest.approx(6056.0781, rel=1e-6)
    assert res.warnings == []
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(res.shape, props, 1e-7)
    assert props.Mass() == pytest.approx(6056.0781, rel=1e-6)


def test_tbc_revit_solid_mesh_is_watertight_and_matches_autocad() -> None:
    lm = load_acis_models(FIXTURES_DIR / "tbc_revit_solid.sat")[0]
    mesh = tessellate_acis_model(lm.model, angular_segments=64, entity_type=lm.entity_type, apply_header_units=False)
    d = mesh.diagnostics
    assert d.is_watertight_manifold
    assert d.boundary_edges == 0
    assert d.non_manifold_edges == 0
    assert d.signed_volume_mm3 == pytest.approx(3.36971e9, rel=1e-3)
    assert mesh.warnings == []


@requires_ocp
def test_tbc_revit_solid_occt_is_closed_and_matches_autocad() -> None:
    from dxf_acis.occt_brep import build_occt_shape_from_model

    lm = load_acis_models(FIXTURES_DIR / "tbc_revit_solid.sat")[0]
    res = build_occt_shape_from_model(lm.model, lm.name, lm.entity_type, apply_header_units=False)
    assert res.is_solid and res.is_valid_brep
    assert res.face_count == 13
    assert res.exact_volume_mm3 == pytest.approx(3.36971e9, rel=1e-3)
    assert res.warnings == []


@pytest.mark.parametrize("handle", ["25D", "2B3", "2B7"])
def test_sliced_sphere_mesh_is_watertight_and_accurate(handle: str) -> None:
    lm = _load_regression_solid(handle)
    ref_vol = REFERENCE[handle]["volume"]

    mesh_64 = tessellate_acis_model(lm.model, angular_segments=64, entity_type=lm.entity_type, apply_header_units=False)
    d64 = mesh_64.diagnostics
    assert d64.is_watertight_manifold
    assert d64.boundary_edges == 0
    assert d64.non_manifold_edges == 0
    assert d64.signed_volume_mm3 == pytest.approx(ref_vol, rel=1e-2)
    assert mesh_64.warnings == []

    mesh_256 = tessellate_acis_model(
        lm.model, angular_segments=256, entity_type=lm.entity_type, apply_header_units=False
    )
    d256 = mesh_256.diagnostics
    assert d256.is_watertight_manifold
    assert d256.boundary_edges == 0
    assert d256.signed_volume_mm3 == pytest.approx(ref_vol, rel=2e-3)


@requires_ocp
@pytest.mark.parametrize(
    ("filename", "autocad_vol"),
    [
        ("rosetta_hemisphere_tilted.sat", 3932.1229),
        ("rosetta_solid.cone.asym.sat", 3816.2066),
        ("rosetta_shell_dome.sat", 588.8628),
    ],
)
def test_nurbs_fixtures_occt_adaptive_precision_matches_autocad(filename: str, autocad_vol: float) -> None:
    from dxf_acis.occt_brep import build_occt_shape_from_model

    lm = load_acis_models(FIXTURES_DIR / filename)[0]
    res = build_occt_shape_from_model(lm.model, lm.name, lm.entity_type, apply_header_units=False)
    assert res.is_solid and res.is_valid_brep
    assert res.exact_volume_mm3 == pytest.approx(autocad_vol, rel=5e-4)
    assert res.warnings == []
