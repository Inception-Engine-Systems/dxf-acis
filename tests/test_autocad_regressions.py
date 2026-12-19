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

from dxf_acis import load_acis_models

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
