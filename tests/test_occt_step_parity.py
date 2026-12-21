# SPDX-License-Identifier: LGPL-2.1-or-later
"""OpenCASCADE (OCP) B-Rep parity and STEP export test suite across all 23 fixtures."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import uuid
from pathlib import Path
from typing import Any

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures"
CONTAINER_NAME = os.environ.get("DXF_ACIS_OCCT_CONTAINER", "sgfk-cad-kernel")


def _has_local_ocp() -> bool:
    try:
        import OCP.BRepCheck  # type: ignore  # noqa: F401
    except ImportError:
        return False
    return True


def _has_docker_occt_container() -> bool:
    if shutil.which("docker") is None:
        return False
    res = subprocess.run(
        [
            "docker",
            "ps",
            "--filter",
            f"name=^{CONTAINER_NAME}$",
            "--filter",
            "status=running",
            "--format",
            "{{.Names}}",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    return CONTAINER_NAME in res.stdout.splitlines()


def _parity_runner_script() -> str:
    return r"""
import json
import subprocess
import sys
from pathlib import Path

from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPControl import STEPControl_Reader

from dxf_acis.occt_brep import dxf_to_occt_shapes, export_step


def main() -> None:
    fixtures_dir = Path(sys.argv[1])
    out_dir = Path(sys.argv[2])
    cli_bin = sys.argv[3]
    out_dir.mkdir(parents=True, exist_ok=True)

    dxf_files = sorted(fixtures_dir.glob("*.dxf"))
    sat_files = sorted(fixtures_dir.glob("*.sat"))
    assert len(dxf_files) == 13, f"Expected 13 DXF fixtures, got {len(dxf_files)}"
    assert len(sat_files) == 10, f"Expected 10 SAT fixtures, got {len(sat_files)}"

    rows = []
    by_file_and_name = {}
    for fp in dxf_files + sat_files:
        shapes = dxf_to_occt_shapes(fp, include_blocks=True, resolve_inserts=True)
        assert len(shapes) > 0, f"{fp.name} produced 0 OCCT shapes"
        for sh in shapes:
            assert sh.shape is not None, f"{fp.name}:{sh.name} returned None shape: {sh.warnings}"
            assert sh.is_valid_brep, f"{fp.name}:{sh.name} failed BRepCheck_Analyzer: {sh.warnings}"
            assert sh.face_count > 0, f"{fp.name}:{sh.name} has 0 faces"
            assert all("unsupported" not in w.lower() and "failed" not in w.lower() and "exception" not in w.lower() for w in sh.warnings), f"{fp.name}:{sh.name} unexpected warnings: {sh.warnings}"
            row = {
                "file": fp.name,
                "name": sh.name,
                "entity_type": sh.entity_type,
                "source_format": sh.source_format,
                "is_solid": sh.is_solid,
                "is_valid_brep": sh.is_valid_brep,
                "face_count": sh.face_count,
                "exact_volume_mm3": round(sh.exact_volume_mm3, 6),
            }
            rows.append(row)
            by_file_and_name[(fp.name, sh.name)] = sh

        # Direct API STEP export
        api_step = out_dir / f"{fp.stem}_api.step"
        export_step(shapes, api_step)
        assert api_step.is_file() and api_step.stat().st_size > 200
        api_text = api_step.read_text(encoding="utf-8", errors="ignore")
        assert "ISO-10303-21;" in api_text and "END-ISO-10303-21;" in api_text

        # CLI `dxf-acis convert --format step`
        cli_step = out_dir / f"{fp.stem}_cli.step"
        cmd = [cli_bin, "convert", str(fp), "-o", str(cli_step), "--format", "step"]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
        assert proc.returncode == 0, f"CLI step export failed for {fp.name}: {proc.stderr}"
        assert cli_step.is_file() and cli_step.stat().st_size > 200
        cli_text = cli_step.read_text(encoding="utf-8", errors="ignore")
        assert "ISO-10303-21;" in cli_text and "END-ISO-10303-21;" in cli_text

        # Round-trip reload representative STEP files through OCCT STEPControl_Reader
        if fp.name in (
            "standin-box-r2000-sat.dxf",
            "standin-box-r2018-sab.dxf",
            "ezdxf_3dsolids.dxf",
            "jscad_acad2017_3Dlines.dxf",
            "rosetta_wall_door_window.sat",
        ):
            reader = STEPControl_Reader()
            status = reader.ReadFile(str(cli_step))
            assert status == IFSelect_RetDone, f"STEPControl_Reader failed on {cli_step.name}"
            roots = reader.TransferRoots()
            assert roots >= 1, f"Transferred {roots} STEP roots for {cli_step.name}"
            reloaded = reader.OneShape()
            assert not reloaded.IsNull(), f"Reloaded STEP shape is null for {cli_step.name}"

    non_region = [r for r in rows if r["entity_type"] != "REGION"]
    assert len(non_region) == 62, f"Expected 62 non-REGION shapes, got {len(non_region)}"
    assert len(rows) == 63, f"Expected 63 total shapes including REGION, got {len(rows)}"
    assert all(r["is_valid_brep"] for r in rows)

    # Quantitative volume parity checks
    for fname in ("standin-box-r2000-sat.dxf", "standin-box-r2018-sab.dxf"):
        box = by_file_and_name[(fname, "3DSOLID_2F")]
        assert box.is_solid
        assert abs(box.exact_volume_mm3 - 1000.0) < 1e-3, f"{fname} vol={box.exact_volume_mm3}"

    s99 = by_file_and_name[("ezdxf_3dsolids.dxf", "3DSOLID_99")]
    sa6 = by_file_and_name[("ezdxf_3dsolids.dxf", "3DSOLID_A6")]
    assert s99.is_solid and abs(s99.exact_volume_mm3 - 875.0) < 1e-3
    assert sa6.is_solid and abs(sa6.exact_volume_mm3 - 901.304) < 0.5

    # One shape per ACIS body (as AutoCAD's ACISIN): the wall and its six door and window parts.
    wall_parts = [sh for (f, _n), sh in by_file_and_name.items() if f == "rosetta_wall_door_window.sat"]
    assert len(wall_parts) == 7 and all(sh.is_solid for sh in wall_parts)
    assert abs(sum(sh.exact_volume_mm3 for sh in wall_parts) - 2020913370.80) < 5.0
    wall = by_file_and_name[("rosetta_wall_door_window.sat", "rosetta_wall_door_window")]
    assert abs(wall.exact_volume_mm3 - 1807338130.80) < 5.0

    extrude = by_file_and_name[("rosetta_nurbs.from_conversion.extrude.sat", "rosetta_nurbs.from_conversion.extrude")]
    assert extrude.is_solid and abs(extrude.exact_volume_mm3 - 6056.078125) < 1e-3

    nurbs_123 = by_file_and_name[("jscad_acad2017_3Dlines.dxf", "EXTRUDEDSURFACE_123")]
    assert nurbs_123.is_valid_brep and nurbs_123.face_count >= 1

    print(
        json.dumps(
            {
                "total_shapes": len(rows),
                "non_region_shapes": len(non_region),
                "valid_shapes": sum(1 for r in rows if r["is_valid_brep"]),
                "valid_solids": sum(1 for r in rows if r["is_valid_brep"] and r["is_solid"]),
                "fixtures_checked": len(dxf_files) + len(sat_files),
            }
        )
    )


if __name__ == "__main__":
    main()
"""


def _run_in_container(tmp_path: Path) -> dict[str, Any]:
    wheel_dir = tmp_path / "dist"
    wheel_dir.mkdir(parents=True, exist_ok=True)
    uv_bin = shutil.which("uv")
    if uv_bin is not None:
        bld = subprocess.run(
            [uv_bin, "build", "--wheel", "--out-dir", str(wheel_dir)],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
    else:
        bld = subprocess.run(
            [sys.executable, "-m", "pip", "wheel", "--no-deps", "--no-build-isolation", "-w", str(wheel_dir), "."],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
    assert bld.returncode == 0, f"Wheel build failed:\n{bld.stdout}\n{bld.stderr}"
    wheels = list(wheel_dir.glob("*.whl"))
    assert len(wheels) == 1, f"Expected 1 wheel in {wheel_dir}, found {wheels}"
    wheel_path = wheels[0]

    runner_local = tmp_path / "occt_parity_runner.py"
    runner_local.write_text(_parity_runner_script(), encoding="utf-8")

    stage = f"/tmp/dxf_acis_occt_{uuid.uuid4().hex[:8]}"
    try:
        subprocess.run(["docker", "exec", CONTAINER_NAME, "mkdir", "-p", stage], check=True)
        subprocess.run(["docker", "cp", str(wheel_path), f"{CONTAINER_NAME}:{stage}/{wheel_path.name}"], check=True)
        subprocess.run(["docker", "cp", str(FIXTURES_DIR), f"{CONTAINER_NAME}:{stage}/fixtures"], check=True)
        subprocess.run(["docker", "cp", str(runner_local), f"{CONTAINER_NAME}:{stage}/runner.py"], check=True)

        shell_cmd = (
            f"python3 -m venv --system-site-packages {stage}/venv && "
            f"{stage}/venv/bin/pip install --quiet --no-deps --no-index {stage}/{wheel_path.name} && "
            f"{stage}/venv/bin/python {stage}/runner.py {stage}/fixtures {stage}/step_out {stage}/venv/bin/dxf-acis"
        )
        res = subprocess.run(
            ["docker", "exec", CONTAINER_NAME, "bash", "-lc", shell_cmd],
            capture_output=True,
            text=True,
            check=False,
        )
        assert res.returncode == 0, f"OCCT container parity run failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
        last_line = [ln.strip() for ln in res.stdout.splitlines() if ln.strip().startswith("{")][-1]
        return json.loads(last_line)
    finally:
        subprocess.run(["docker", "exec", CONTAINER_NAME, "rm", "-rf", stage], check=False)


def test_occt_brep_and_step_parity_all_23_fixtures(tmp_path: Path) -> None:
    if _has_local_ocp():
        runner_local = tmp_path / "occt_parity_runner.py"
        runner_local.write_text(_parity_runner_script(), encoding="utf-8")
        cli_bin = str(Path(sys.executable).with_name("dxf-acis"))
        if not Path(cli_bin).exists():
            cli_bin = shutil.which("dxf-acis") or "dxf-acis"
        res = subprocess.run(
            [sys.executable, str(runner_local), str(FIXTURES_DIR), str(tmp_path / "step_out"), cli_bin],
            capture_output=True,
            text=True,
            check=False,
        )
        assert res.returncode == 0, f"Local OCCT parity failed:\n{res.stdout}\n{res.stderr}"
        summary = json.loads([ln.strip() for ln in res.stdout.splitlines() if ln.strip().startswith("{")][-1])
    elif _has_docker_occt_container():
        summary = _run_in_container(tmp_path)
    else:
        pytest.skip(f"Neither local OCP nor running Docker container '{CONTAINER_NAME}' is available.")

    assert summary["fixtures_checked"] == 23
    assert summary["non_region_shapes"] == 62
    assert summary["total_shapes"] == 63
    assert summary["valid_shapes"] == 63


if __name__ == "__main__":
    import tempfile

    with tempfile.TemporaryDirectory() as td:
        tmp = Path(td)
        if _has_docker_occt_container():
            print(json.dumps(_run_in_container(tmp), indent=2))
        elif _has_local_ocp():
            test_occt_brep_and_step_parity_all_23_fixtures(tmp)
            print("LOCAL OCCT PARITY PASS")
        else:
            raise SystemExit(f"No OCP or running {CONTAINER_NAME} container found.")
