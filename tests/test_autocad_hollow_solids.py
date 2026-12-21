# SPDX-License-Identifier: LGPL-2.1-or-later
"""Solids with hollow spaces, checked against AutoCAD MASSPROP on an AutoCAD-authored fixture.

A hollow space that does not reach the outside of a solid is stored by ACIS as a further shell of the same lump.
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
FIXTURE = REGRESSIONS_DIR / "autocad_hollow_solids.dxf"
MANIFEST = next(
    f
    for f in json.loads((REGRESSIONS_DIR / "MANIFEST.json").read_text(encoding="utf-8"))["fixtures"]
    if f["filename"] == FIXTURE.name
)
REFERENCE = {row["layer"]: row for row in MANIFEST["reference"]["solids"]}
UNIT = MANIFEST["acis_header_units_mm"]


def _has_ocp() -> bool:
    try:
        import OCP.BRepGProp  # type: ignore  # noqa: F401
    except ImportError:
        return False
    return True


requires_ocp = pytest.mark.skipif(not _has_ocp(), reason="OpenCASCADE (OCP) not installed")


def load_solids() -> dict[str, Any]:
    models = load_acis_models(FIXTURE, include_blocks=True, resolve_inserts=False)
    by_handle = {lm.handle.upper(): lm for lm in models if lm.entity_type == "3DSOLID"}
    return {layer: by_handle[row["handle"]] for layer, row in REFERENCE.items()}


def test_fixture_matches_manifest() -> None:
    data = FIXTURE.read_bytes()
    assert len(data) == MANIFEST["file_size_bytes"]
    assert hashlib.sha256(data).hexdigest() == MANIFEST["sha256"]


def test_fixture_solids_have_several_shells_per_lump() -> None:
    shells = {}
    for layer, lm in load_solids().items():
        types = [rec.entity_type for rec in lm.model.records.values()]
        shells[layer] = (types.count("lump"), types.count("shell"))
        assert lm.model.header.units_scale_mm == UNIT
    assert shells == {
        "VOID_SPHERE": (1, 2),
        "VOID_BOX": (1, 2),
        "TWO_VOIDS": (1, 3),
        "VOID_WITH_ISLAND": (2, 3),
        "VOIDS_EDGE_TOUCH": (1, 2),
        "VOID_TORUS": (1, 2),
        "VOID_CYL_CONE": (1, 3),
        "SPHERE_SHELL": (1, 2),
    }


@pytest.mark.parametrize("layer", ["VOID_BOX", "TWO_VOIDS", "VOID_WITH_ISLAND", "VOIDS_EDGE_TOUCH"])
def test_mesh_subtracts_hollow_spaces(layer: str) -> None:
    """The mesh route already takes hollow spaces off the volume; flat-faced solids are exact."""
    mesh = tessellate_acis_model(load_solids()[layer].model, angular_segments=8)
    assert mesh.diagnostics.signed_volume_mm3 / UNIT**3 == pytest.approx(REFERENCE[layer]["volume"], rel=1e-9)


def occt_build(lm: Any) -> Any:
    from dxf_acis.occt_brep import build_occt_shape_from_model

    res = build_occt_shape_from_model(lm.model, lm.name, lm.entity_type)
    assert res.shape is not None, res.warnings
    return res


def occt_volume_centroid(shape: Any) -> tuple[float, tuple[float, float, float]]:
    """Volume and centroid converted back to drawing units."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    c = props.CentreOfMass()
    return props.Mass() / UNIT**3, (c.X() / UNIT, c.Y() / UNIT, c.Z() / UNIT)


def occt_count(shape: Any, kind: str) -> int:
    from OCP import TopAbs
    from OCP.TopExp import TopExp_Explorer

    n = 0
    exp = TopExp_Explorer(shape, getattr(TopAbs, f"TopAbs_{kind}"))
    while exp.More():
        n += 1
        exp.Next()
    return n


@requires_ocp
@pytest.mark.parametrize("layer", sorted(REFERENCE))
def test_occt_hollow_solids_match_autocad(layer: str) -> None:
    """Hollow spaces used to come out as extra solids, so their volume was added instead of taken off."""
    res = occt_build(load_solids()[layer])
    assert res.is_solid and res.is_valid_brep
    volume, centroid = occt_volume_centroid(res.shape)
    ref = REFERENCE[layer]
    assert volume == pytest.approx(ref["volume"], rel=1e-6)
    assert centroid == pytest.approx(tuple(ref["centroid"]), abs=1e-4)


@requires_ocp
def test_occt_hollow_space_is_an_inner_shell_of_one_solid() -> None:
    shape = occt_build(load_solids()["TWO_VOIDS"]).shape
    assert (occt_count(shape, "SOLID"), occt_count(shape, "SHELL")) == (1, 3)
    # the block that lies loose inside the hollow space is a second lump, so a second solid
    shape = occt_build(load_solids()["VOID_WITH_ISLAND"]).shape
    assert (occt_count(shape, "SOLID"), occt_count(shape, "SHELL")) == (2, 3)


@requires_ocp
def test_occt_boolean_sees_the_hollow_space() -> None:
    """A block inside the hollow space shares no material with the solid (it used to share all of its own)."""
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.gp import gp_Pnt

    shape = occt_build(load_solids()["VOID_BOX"]).shape  # box 40..60 x 0..20 x 0..20, hollow 44..52 x 5..12 x 6..16
    inside = BRepPrimAPI_MakeBox(gp_Pnt(45 * UNIT, 6 * UNIT, 7 * UNIT), gp_Pnt(51 * UNIT, 11 * UNIT, 15 * UNIT)).Shape()
    across = BRepPrimAPI_MakeBox(gp_Pnt(42 * UNIT, 6 * UNIT, 7 * UNIT), gp_Pnt(51 * UNIT, 11 * UNIT, 15 * UNIT)).Shape()
    assert occt_volume_centroid(BRepAlgoAPI_Common(shape, inside).Shape())[0] == pytest.approx(0.0, abs=1e-9)
    assert occt_volume_centroid(BRepAlgoAPI_Common(shape, across).Shape())[0] == pytest.approx(2 * 5 * 8, rel=1e-9)
