# SPDX-License-Identifier: LGPL-2.1-or-later
"""AOUSD manifold provenance and deterministic fixture hash verification."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

from dxf_acis import (
    compute_mesh_diagnostics,
    dxf_to_acis_meshes,
    export_glb,
    load_acis_models,
    tessellate_acis_model,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures"
VECTORS_PATH = REPO_ROOT / "docs" / "aousd-validation-vectors.json"


def test_aousd_validation_vectors_match_manifold_and_provenance(tmp_path: Path) -> None:
    """Verify SHA-256 fixture provenance, closed-manifold invariants, and GLB export."""
    manifest = json.loads(VECTORS_PATH.read_text(encoding="utf-8"))
    assert manifest["standard"] == "AOUSD-Core-Manifold-Provenance-v1"
    vectors = manifest["vectors"]
    assert len(vectors) >= 6

    for vec in vectors:
        fixture_path = FIXTURES_DIR / vec["fixture"]
        assert fixture_path.is_file(), f"Missing fixture {fixture_path}"
        actual_sha = hashlib.sha256(fixture_path.read_bytes()).hexdigest()
        assert actual_sha == vec["sha256"], f"Provenance SHA mismatch on {vec['fixture']}"

        if vec["format"] == "dxf":
            meshes = dxf_to_acis_meshes(fixture_path)
        else:
            models = load_acis_models(fixture_path)
            meshes = [tessellate_acis_model(m.model) for m in models]

        assert len(meshes) == vec["expectedSolidCount"]
        diags = [compute_mesh_diagnostics(m.vertices, m.faces) for m in meshes]
        if vec["requireWatertightManifold"]:
            assert all(d.is_watertight_manifold for d in diags)
            assert all(d.boundary_edges == 0 and d.non_manifold_edges == 0 for d in diags)

        first = diags[0]
        exp_first = vec["firstSolid"]
        assert first.vertex_count == exp_first["vertexCount"]
        assert first.face_count == exp_first["faceCount"]
        assert first.boundary_edges == exp_first["boundaryEdges"]
        assert first.non_manifold_edges == exp_first["nonManifoldEdges"]
        assert first.euler_chi == exp_first["eulerChi"]

        glb_path = tmp_path / f"{fixture_path.stem}.glb"
        export_glb(meshes[0], glb_path)
        assert glb_path.read_bytes()[:4] == b"glTF"
