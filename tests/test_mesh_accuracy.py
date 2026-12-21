# SPDX-License-Identifier: LGPL-2.1-or-later
"""Mesh-route accuracy against AutoCAD MASSPROP on the AutoCAD-authored regression fixtures.

The references are in tests/fixtures/regressions/MANIFEST.json (drawing units, so the meshes are built with
apply_header_units=False). The mesh volume plus MeshResult.volume_correction is compared, so curved faces are held
to a tight tolerance and not to their faceting error. Each case runs twice: as installed, and with shapely blocked
(the zero-dependency path, which bridges holes and ear-clips instead of using a constrained Delaunay triangulation).
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import pytest

from dxf_acis import load_acis_models, tessellate_acis_model
from dxf_acis.mesh import parse_acis_sat

FIXTURES = Path(__file__).resolve().parent / "fixtures"
REGRESSIONS = FIXTURES / "regressions"
MANIFEST = json.loads((REGRESSIONS / "MANIFEST.json").read_text(encoding="utf-8"))["fixtures"]
CASES = [(fx["filename"], row["handle"]) for fx in MANIFEST for row in fx["reference"]["solids"]]
REFERENCE = {(fx["filename"], row["handle"]): row for fx in MANIFEST for row in fx["reference"]["solids"]}
IDS = [f"{f.split('.')[0]}-{REFERENCE[(f, h)]['layer']}-{h}" for f, h in CASES]

# Solids whose faces touch along an edge: the mesh is closed but has non-manifold edges, as in AutoCAD.
NON_MANIFOLD = {"EDGE_TOUCH_UNION", "VOIDS_EDGE_TOUCH"}

_MODELS: dict[str, dict[str, Any]] = {}


def solid(filename: str, handle: str) -> Any:
    if filename not in _MODELS:
        _MODELS[filename] = {
            lm.handle.upper(): lm
            for lm in load_acis_models(REGRESSIONS / filename, include_blocks=True, resolve_inserts=False)
            if lm.entity_type == "3DSOLID"
        }
    return _MODELS[filename][handle]


@pytest.fixture(params=["installed", "no_shapely"])
def triangulator(request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch) -> str:
    if request.param == "no_shapely":
        monkeypatch.setitem(sys.modules, "shapely", None)  # import shapely now raises ImportError
    return request.param


@pytest.mark.parametrize(("filename", "handle"), CASES, ids=IDS)
def test_mesh_volume_matches_autocad(filename: str, handle: str, triangulator: str) -> None:
    lm = solid(filename, handle)
    mesh = tessellate_acis_model(lm.model, lm.name, apply_header_units=False)
    volume = mesh.diagnostics.signed_volume_mm3 + mesh.volume_correction
    assert volume == pytest.approx(REFERENCE[(filename, handle)]["volume"], rel=2.5e-3)
    if REFERENCE[(filename, handle)]["layer"] not in NON_MANIFOLD:
        assert mesh.diagnostics.is_watertight_manifold


@pytest.mark.parametrize("handle", ["25D", "2B3", "2B7"])
def test_sliced_sphere_mesh_is_closed_and_on_the_material_side(handle: str, triangulator: str) -> None:
    """Sphere faces trimmed by one circle used to be unwrapped about the z axis: open mesh, up to 97 % of the volume lost."""
    lm = solid("autocad_regressions.dxf", handle)
    mesh = tessellate_acis_model(lm.model, lm.name, apply_header_units=False)
    assert mesh.diagnostics.is_watertight_manifold
    assert mesh.diagnostics.signed_volume_mm3 > 0.99 * REFERENCE[("autocad_regressions.dxf", handle)]["volume"]


def test_curvature_correction_removes_the_faceting_bias(triangulator: str) -> None:
    """A torus-shaped hollow space: the faceted volume is off by 0.27 %, the corrected one by less than 0.01 %."""
    lm = solid("autocad_hollow_solids.dxf", "296")
    mesh = tessellate_acis_model(lm.model, lm.name, apply_header_units=False)
    ref = REFERENCE[("autocad_hollow_solids.dxf", "296")]["volume"]
    assert mesh.volume_correction != 0.0
    assert abs(mesh.diagnostics.signed_volume_mm3 + mesh.volume_correction - ref) < 1e-4 * ref


@pytest.mark.parametrize(
    ("filename", "autocad"),
    [
        ("rosetta_hemisphere_tilted.sat", 3932.1229),
        ("rosetta_shell_dome.sat", 588.8628),
        ("rosetta_solid.cone.asym.sat", 3816.2066),
    ],
)
def test_spline_faces_are_refined_onto_the_surface(filename: str, autocad: float, triangulator: str) -> None:
    """AutoCAD MASSPROP values from issue #6. The mesh route was 30 %, 9 % and 14 % off.

    The tolerance is 1.5 %: spline faces get no curvature correction, so the mesh stays a little small (0.4 % with
    shapely, 1.1 % without for the hemisphere, whose facets are coarser).
    """
    model = parse_acis_sat((FIXTURES / filename).read_text(encoding="utf-8", errors="replace"))
    mesh = tessellate_acis_model(model, filename, apply_header_units=False)
    assert mesh.diagnostics.signed_volume_mm3 + mesh.volume_correction == pytest.approx(autocad, rel=1.5e-2)
