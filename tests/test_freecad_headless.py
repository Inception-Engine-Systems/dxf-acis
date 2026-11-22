# SPDX-License-Identifier: LGPL-2.1-or-later
"""End-to-end headless FreeCAD 1.1.4 Add-on & native Part B-Rep verification suite.

Supports both:
1. Direct execution via FreeCAD: `freecadcmd tests/test_freecad_headless.py`
2. Pytest execution via subprocess when `FREECADCMD` (or local `.tools`) is available.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures"
ADDON_SRC_DIR = REPO_ROOT / "freecad_addon"
PKG_SRC_DIR = REPO_ROOT / "src" / "dxf_acis"


def _find_freecadcmd() -> Path | None:
    env_fc = os.environ.get("FREECADCMD")
    if env_fc and Path(env_fc).is_file():
        return Path(env_fc)
    # Relative workspace tools cache outside this git repository
    workspace_fc = (
        REPO_ROOT.parents[1]
        / "workspaces"
        / "freecad-acis-3dsolid-cleanroom"
        / ".tools"
        / "freecad-1.1.4"
        / "squashfs-root"
        / "usr"
        / "bin"
        / "freecadcmd"
    )
    if workspace_fc.is_file():
        return workspace_fc
    which_fc = shutil.which("freecadcmd") or shutil.which("FreeCADCmd")
    if which_fc:
        return Path(which_fc)
    return None


def _default_report_path() -> Path:
    env_rep = os.environ.get("FREECAD_VERIFICATION_REPORT")
    if env_rep:
        return Path(env_rep)
    tools_dir = REPO_ROOT.parents[1] / "workspaces" / "freecad-acis-3dsolid-cleanroom" / ".tools"
    if tools_dir.is_dir():
        return tools_dir / "freecad_1_1_4_verification_report.json"
    return Path(tempfile.gettempdir()) / "freecad_1_1_4_verification_report.json"


def _stage_isolated_addon_home(base_dir: Path) -> Path:
    user_home = base_dir / "freecad_user_home"
    mod_dir = user_home / "Mod" / "ACIS_DXF_Importer"
    mod_dir.mkdir(parents=True, exist_ok=True)
    for item in ADDON_SRC_DIR.iterdir():
        if item.name == "__pycache__":
            continue
        dest = mod_dir / item.name
        if item.is_dir():
            shutil.copytree(item, dest, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        else:
            shutil.copy2(item, dest)
    shutil.copytree(
        PKG_SRC_DIR,
        mod_dir / "dxf_acis",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
    )
    return user_home


def _run_inner_freecad_verification(report_path: Path) -> dict[str, Any]:
    """Execute inside an isolated FREECAD_USER_HOME FreeCAD 1.1.4 process."""
    import FreeCAD
    import importACISDXF
    import InitGui  # noqa: F401 - verify headless guard

    # 1. Verify Init.py registered import types cleanly on startup
    for ext in ("dxf", "sat", "sab"):
        handlers = FreeCAD.getImportType(ext)
        assert "importACISDXF" in handlers, f"Init.py failed to register importACISDXF for .{ext}: {handlers}"

    dxf_files = sorted(FIXTURES_DIR.glob("*.dxf"))
    sat_files = sorted(FIXTURES_DIR.glob("*.sat"))
    assert len(dxf_files) == 13, f"Expected 13 DXF fixtures, found {len(dxf_files)}"
    assert len(sat_files) == 10, f"Expected 10 SAT fixtures, found {len(sat_files)}"

    report: dict[str, Any] = {
        "freecad_version": list(FreeCAD.Version()),
        "user_app_data_dir": FreeCAD.getUserAppDataDir(),
        "import_types": {ext: list(FreeCAD.getImportType(ext)) for ext in ("dxf", "sat", "sab")},
        "dxf_results": {},
        "sat_results": {},
        "standin_roundtrip": {},
    }

    with tempfile.TemporaryDirectory() as td:
        tmp_export = Path(td)

        # 2. Stand-in boxes (@linghengqian R2000 SAT & R2018 SAB) full Part::Feature + FCStd + STEP round-trip
        for fname in ("standin-box-r2000-sat.dxf", "standin-box-r2018-sab.dxf"):
            fpath = FIXTURES_DIR / fname
            doc = FreeCAD.newDocument(f"roundtrip_{fpath.stem.replace('-', '_')}")
            importACISDXF.insert(str(fpath), doc.Name)
            assert len(doc.Objects) == 1, f"{fname}: expected 1 object, got {len(doc.Objects)}"
            obj = doc.Objects[0]
            assert obj.TypeId == "Part::Feature", f"{fname}: expected Part::Feature, got {obj.TypeId}"
            sh = obj.Shape
            assert sh.isValid(), f"{fname}: Shape.isValid() is False"
            assert sh.ShapeType == "Solid", f"{fname}: expected Solid, got {sh.ShapeType}"
            assert abs(sh.Volume - 1000.0) < 1e-3, f"{fname}: unexpected volume {sh.Volume}"
            bb = sh.BoundBox
            assert abs(bb.XLength - 10.0) < 1e-3, f"{fname}: XLength={bb.XLength}"
            assert abs(bb.YLength - 10.0) < 1e-3, f"{fname}: YLength={bb.YLength}"
            assert abs(bb.ZLength - 10.0) < 1e-3, f"{fname}: ZLength={bb.ZLength}"

            fcstd_path = tmp_export / f"{fpath.stem}.FCStd"
            step_path = tmp_export / f"{fpath.stem}.step"
            doc.saveAs(str(fcstd_path))
            sh.exportStep(str(step_path))
            assert fcstd_path.is_file() and fcstd_path.stat().st_size > 1000
            assert step_path.is_file() and step_path.stat().st_size > 200
            step_txt = step_path.read_text(encoding="utf-8", errors="ignore")
            assert "ISO-10303-21;" in step_txt and "END-ISO-10303-21;" in step_txt
            FreeCAD.closeDocument(doc.Name)

            reloaded_doc = FreeCAD.openDocument(str(fcstd_path))
            assert len(reloaded_doc.Objects) == 1
            robj = reloaded_doc.Objects[0]
            assert robj.TypeId == "Part::Feature"
            assert robj.Shape.isValid()
            assert robj.Shape.ShapeType == "Solid"
            assert abs(robj.Shape.Volume - sh.Volume) < 1e-6
            report["standin_roundtrip"][fname] = {
                "shape_type": robj.Shape.ShapeType,
                "volume_mm3": round(robj.Shape.Volume, 6),
                "bbox_mm": [round(bb.XLength, 6), round(bb.YLength, 6), round(bb.ZLength, 6)],
                "fcstd_bytes": fcstd_path.stat().st_size,
                "step_bytes": step_path.stat().st_size,
            }
            FreeCAD.closeDocument(reloaded_doc.Name)

        # Also exercise importACISDXF.open() on standin-box-r2000-sat.dxf
        opened_doc = importACISDXF.open(str(FIXTURES_DIR / "standin-box-r2000-sat.dxf"))
        assert len(opened_doc.Objects) == 1
        assert opened_doc.Objects[0].TypeId == "Part::Feature"
        assert abs(opened_doc.Objects[0].Shape.Volume - 1000.0) < 1e-3
        FreeCAD.closeDocument(opened_doc.Name)

        # 3. All 13 real AutoCAD DXF fixtures (11 original + 2 stand-in boxes)
        orig_dxf_solid_count = 0
        all_dxf_solid_count = 0
        dxf_by_file_label: dict[tuple[str, str], dict[str, Any]] = {}

        for dxf_path in dxf_files:
            doc = FreeCAD.newDocument(f"dxf_{dxf_path.stem.replace('-', '_')}")
            importACISDXF.insert(str(dxf_path), doc.Name)
            assert len(doc.Objects) > 0, f"{dxf_path.name} imported 0 FreeCAD objects"
            rows = []
            for obj in doc.Objects:
                assert obj.TypeId == "Part::Feature", (
                    f"{dxf_path.name}:{obj.Label} unexpected TypeId {obj.TypeId} (expected Part::Feature)"
                )
                sh = obj.Shape
                assert not sh.isNull(), f"{dxf_path.name}:{obj.Label} shape is null"
                assert sh.isValid(), f"{dxf_path.name}:{obj.Label} shape is invalid"
                assert len(sh.Faces) >= 1, f"{dxf_path.name}:{obj.Label} has 0 faces"
                is_solid = sh.ShapeType == "Solid" or len(sh.Solids) > 0
                is_surface_or_region = "EXTRUDEDSURFACE" in obj.Label or "REGION" in obj.Label or "SURFACE" in obj.Label
                if not is_surface_or_region:
                    assert sh.ShapeType == "Solid", f"{dxf_path.name}:{obj.Label} expected Solid, got {sh.ShapeType}"
                    assert sh.Volume > 0.0, f"{dxf_path.name}:{obj.Label} non-positive volume {sh.Volume}"
                    all_dxf_solid_count += 1
                    if dxf_path.name not in ("standin-box-r2000-sat.dxf", "standin-box-r2018-sab.dxf"):
                        orig_dxf_solid_count += 1

                row = {
                    "label": obj.Label,
                    "type_id": obj.TypeId,
                    "shape_type": sh.ShapeType,
                    "is_valid": bool(sh.isValid()),
                    "is_solid": is_solid,
                    "face_count": len(sh.Faces),
                    "volume_mm3": round(abs(float(sh.Volume)), 6) if is_solid else 0.0,
                    "surface_types": [f.Surface.TypeId for f in sh.Faces[:8]],
                }
                rows.append(row)
                dxf_by_file_label[(dxf_path.name, obj.Label)] = row
            report["dxf_results"][dxf_path.name] = rows
            FreeCAD.closeDocument(doc.Name)

        assert orig_dxf_solid_count == 32, f"Expected 32 solids from 11 DXFs, got {orig_dxf_solid_count}"
        assert all_dxf_solid_count == 34, f"Expected 34 solids across all 13 DXFs, got {all_dxf_solid_count}"

        # Quantitative DXF volume & NURBS checks
        assert abs(dxf_by_file_label[("ezdxf_3dsolids.dxf", "_3DSOLID_99")]["volume_mm3"] - 875.0) < 1e-3
        assert 895.0 < dxf_by_file_label[("ezdxf_3dsolids.dxf", "_3DSOLID_A5")]["volume_mm3"] < 906.0
        assert abs(dxf_by_file_label[("ezdxf_3dsolids.dxf", "_3DSOLID_A6")]["volume_mm3"] - 901.304) < 0.5
        nurbs_123 = dxf_by_file_label[("jscad_acad2017_3Dlines.dxf", "EXTRUDEDSURFACE_123")]
        assert nurbs_123["is_valid"] and nurbs_123["face_count"] >= 1
        assert "Part::GeomBSplineSurface" in nurbs_123["surface_types"]

        # 4. All 10 real industrial/Revit/Vectorworks SAT files
        sat_vols: dict[str, float] = {}
        for sat_path in sat_files:
            doc = FreeCAD.newDocument(f"sat_{sat_path.stem.replace('.', '_').replace('-', '_')}")
            importACISDXF.insert(str(sat_path), doc.Name)
            assert len(doc.Objects) == 1, f"{sat_path.name}: expected 1 object, got {len(doc.Objects)}"
            obj = doc.Objects[0]
            assert obj.TypeId == "Part::Feature", f"{sat_path.name}: expected Part::Feature, got {obj.TypeId}"
            sh = obj.Shape
            assert not sh.isNull() and sh.isValid(), f"{sat_path.name}: invalid Part shape"
            assert len(sh.Faces) >= 1, f"{sat_path.name}: 0 faces"
            has_solid = len(sh.Solids) > 0
            vol = abs(float(sh.Volume)) if has_solid else 0.0
            sat_vols[sat_path.name] = vol
            report["sat_results"][sat_path.name] = {
                "label": obj.Label,
                "type_id": obj.TypeId,
                "shape_type": sh.ShapeType,
                "is_valid": bool(sh.isValid()),
                "has_solid": has_solid,
                "face_count": len(sh.Faces),
                "volume_mm3": round(vol, 6),
            }
            FreeCAD.closeDocument(doc.Name)

        assert abs(sat_vols["rosetta_wall_door_window.sat"] - 2020913370.80) < 5.0, (
            f"Unexpected rosetta_wall_door_window.sat volume: {sat_vols['rosetta_wall_door_window.sat']}"
        )
        assert abs(sat_vols["ansys_implant_rod.sat"] - 791.730) < 1.0
        assert abs(sat_vols["rosetta_shell_dome.sat"] - 589.090) < 0.5
        assert abs(sat_vols["rosetta_extrude.asym.sat"] - 35570.312) < 1.0

    report["summary"] = {
        "dxf_files": len(dxf_files),
        "sat_files": len(sat_files),
        "orig_dxf_solids": orig_dxf_solid_count,
        "all_dxf_solids": all_dxf_solid_count,
        "sat_part_features": len(sat_files),
        "all_passed": True,
    }
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def _spawn_isolated_freecad(freecad_bin: Path, report_path: Path) -> dict[str, Any]:
    with tempfile.TemporaryDirectory() as td:
        user_home = _stage_isolated_addon_home(Path(td))
        env = dict(os.environ)
        env["FREECAD_USER_HOME"] = str(user_home)
        env["DXF_ACIS_FREECAD_INNER"] = "1"
        env["FREECAD_VERIFICATION_REPORT"] = str(report_path)
        proc = subprocess.run(
            [str(freecad_bin), str(Path(__file__).resolve())],
            cwd=str(REPO_ROOT),
            env=env,
            capture_output=True,
            text=True,
            check=False,
        )
        assert proc.returncode == 0, (
            f"FreeCAD headless verification failed (rc={proc.returncode}):\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
        assert report_path.is_file(), f"Missing JSON verification receipt at {report_path}"
        return json.loads(report_path.read_text(encoding="utf-8"))


def test_freecad_1_1_4_addon_and_brep_suite() -> None:
    import pytest

    freecad_bin = _find_freecadcmd()
    if freecad_bin is None:
        pytest.skip("FREECADCMD not found; skipping headless FreeCAD 1.1.4 suite.")
    report_path = _default_report_path()
    report = _spawn_isolated_freecad(freecad_bin, report_path)
    assert report["summary"]["all_passed"] is True
    assert report["summary"]["orig_dxf_solids"] == 32
    assert report["summary"]["all_dxf_solids"] == 34
    assert report["summary"]["sat_part_features"] == 10


def _main() -> int:
    import traceback

    try:
        rep_path = _default_report_path()
        if os.environ.get("DXF_ACIS_FREECAD_INNER") == "1":
            res = _run_inner_freecad_verification(rep_path)
            print("FREECAD_HEADLESS_PASS", json.dumps(res["summary"]))
            return 0
        fc_bin = _find_freecadcmd()
        if fc_bin is None:
            print("FREECADCMD binary not found.", file=sys.stderr)
            return 1
        res = _spawn_isolated_freecad(fc_bin, rep_path)
        print("FREECAD_HEADLESS_PASS", json.dumps(res["summary"]))
        print(f"Report written to {rep_path}")
        return 0
    except Exception:  # noqa: BLE001
        traceback.print_exc()
        return 1


if __name__ == "__main__" or ("FreeCAD" in sys.modules and __name__ == "test_freecad_headless"):
    _rc = _main()
    if _rc != 0:
        sys.exit(_rc)
