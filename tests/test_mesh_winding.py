# SPDX-License-Identifier: LGPL-2.1-or-later
"""Every closed mesh must wind consistently: each directed edge is used once, and its reverse once.

compute_mesh_diagnostics counts undirected edges only, so a triangle wound the wrong way inside a closed mesh passes
is_watertight_manifold and still takes its share of the volume with the wrong sign.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from dxf_acis import load_acis_models, tessellate_acis_model

FIXTURES = Path(__file__).resolve().parent / "fixtures"
REGRESSIONS = FIXTURES / "regressions"
# Solids that touch along an edge: that edge is used by four triangles, in both directions twice.
NON_MANIFOLD = {"EDGE_TOUCH_UNION", "VOIDS_EDGE_TOUCH"}


def wrong_directed_edges(faces: list[tuple[int, int, int]]) -> int:
    used: dict[tuple[int, int], int] = {}
    for tri in faces:
        for i in range(3):
            edge = (tri[i], tri[(i + 1) % 3])
            used[edge] = used.get(edge, 0) + 1
    return sum(1 for (a, b), n in used.items() if n > 1 or (b, a) not in used)


def closed_meshes() -> list[tuple[str, Any]]:
    out: list[tuple[str, Any]] = []
    for path in sorted(FIXTURES.glob("*.sat")):
        for lm in load_acis_models(path):
            out.append((lm.name, lm))
    for fx in json.loads((REGRESSIONS / "MANIFEST.json").read_text(encoding="utf-8"))["fixtures"]:
        layers = {row["handle"]: row["layer"] for row in fx["reference"]["solids"]}
        for lm in load_acis_models(REGRESSIONS / fx["filename"], include_blocks=True, resolve_inserts=False):
            if lm.handle.upper() in layers and layers[lm.handle.upper()] not in NON_MANIFOLD:
                out.append((f"{fx['filename'].split('.')[0]}-{layers[lm.handle.upper()]}", lm))
    return out


CASES = closed_meshes()


@pytest.mark.parametrize("lm", [c[1] for c in CASES], ids=[c[0] for c in CASES])
def test_closed_meshes_wind_consistently(lm: Any) -> None:
    mesh = tessellate_acis_model(lm.model, lm.name, entity_type=lm.entity_type)
    if not mesh.diagnostics.is_watertight_manifold or lm.entity_type != "3DSOLID":
        pytest.skip("open mesh or sheet: no closed winding to check")
    assert wrong_directed_edges(mesh.faces) == 0


def test_cone_with_a_periodic_spline_side_face_has_its_volume() -> None:
    """The side face of rosetta_solid.cone.asym.sat is a periodic spline ruled up to the apex. Seven of its 32 triangles
    were wound inward (their (u, v) centroid lies on the far side of the surface), so the mesh was 14 % small."""
    lm = load_acis_models(FIXTURES / "rosetta_solid.cone.asym.sat")[0]
    mesh = tessellate_acis_model(lm.model, lm.name, entity_type=lm.entity_type)
    assert wrong_directed_edges(mesh.faces) == 0
    # AutoCAD MASSPROP 3816.2066; the 32-gon base of this mesh is inscribed, hence the small deficit
    assert mesh.diagnostics.signed_volume_mm3 == pytest.approx(3816.2066, rel=1e-2)
