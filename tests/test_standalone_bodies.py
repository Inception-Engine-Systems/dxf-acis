# SPDX-License-Identifier: LGPL-2.1-or-later
"""A standalone .sat file with several ACIS bodies loads as one entity per body, as AutoCAD 2027's ACISIN does.

Reference values: ACISIN of each fixture into a new drawing, then the entity types created and MASSPROP of each
3DSOLID (World UCS, LUPREC 8).
"""

from __future__ import annotations

from pathlib import Path

import pytest

from dxf_acis import load_acis_models, tessellate_acis_model

FIXTURES = Path(__file__).resolve().parent / "fixtures"


def volumes(name: str) -> list[tuple[str, float]]:
    out = []
    for lm in load_acis_models(FIXTURES / name):
        mesh = tessellate_acis_model(lm.model, lm.name, entity_type=lm.entity_type)
        out.append((lm.entity_type, mesh.diagnostics.signed_volume_mm3))
    return out


def test_wall_door_window_is_seven_solids() -> None:
    """AutoCAD: 7 3DSOLIDs. Merged into one entity they gave the right total but one solid instead of seven."""
    got = volumes("rosetta_wall_door_window.sat")
    assert [t for t, _ in got] == ["3DSOLID"] * 7
    autocad = [1807338130.0, 17640000.0, 77102970.0, 77102970.0, 26200000.0, 12100000.0, 3429300.0]
    assert sorted(v for _, v in got) == pytest.approx(sorted(autocad), abs=1.0)


def test_solid_with_loose_sheet_faces_is_not_counted_twice() -> None:
    """AutoCAD: one 3DSOLID of 6056.078125 and six single-face REGIONs that repeat its faces.

    Merged into one entity, the six sheets closed up the same box again and the volume came out exactly twice.
    """
    got = volumes("rosetta_nurbs.from_conversion.extrude.sat")
    assert [t for t, _ in got] == ["3DSOLID"] + ["SURFACE"] * 6
    assert got[0][1] == pytest.approx(6056.078125, abs=1e-6)
    assert all(v == 0.0 for _, v in got[1:])


def test_revit_solid_and_its_two_sheet_faces_are_separate() -> None:
    """AutoCAD: one 3DSOLID and two REGIONs."""
    types = [lm.entity_type for lm in load_acis_models(FIXTURES / "tbc_revit_solid.sat")]
    assert types == ["3DSOLID", "SURFACE", "SURFACE"]


def test_single_body_file_is_unchanged() -> None:
    loaded = load_acis_models(FIXTURES / "rosetta_solid.cone.asym.sat")
    assert len(loaded) == 1
    assert loaded[0].name == "rosetta_solid.cone.asym"
