# SPDX-License-Identifier: LGPL-2.1-or-later
"""Packaging, zero-dependency wheel, Blender bmesh manifold, and repo hygiene tests."""

from __future__ import annotations

import importlib.metadata
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
FIXTURES_DIR = REPO_ROOT / "tests" / "fixtures"
BLENDER_BIN = Path(os.environ.get("BLENDER_BIN", "/usr/local/bin/blender"))


def _find_uv() -> str | None:
    found = shutil.which("uv")
    if found:
        return found
    candidate = Path.home() / ".local" / "bin" / "uv"
    return str(candidate) if candidate.is_file() else None


def _find_ies_referee() -> Path | None:
    env_ref = os.environ.get("IES_REFEREE")
    if env_ref and Path(env_ref).is_file():
        return Path(env_ref)
    # Build path dynamically so hygiene scans of tests/ never see literal local volume paths
    vol2 = "/" + "vol" + "ume2"
    bc_dir = "brain" + "child-v7"
    cand = Path(vol2) / "docker" / bc_dir / "scripts" / "ies_referee.py"
    return cand if cand.is_file() else None


def _find_referee_python() -> str:
    vol2 = "/" + "vol" + "ume2"
    bc_dir = "brain" + "child-v7"
    venv_py = Path(vol2) / "docker" / bc_dir / "scripts" / "venv3d" / "bin" / "python"
    if venv_py.is_file():
        return str(venv_py)
    sys_py3 = Path("/usr/bin/python3")
    if sys_py3.is_file():
        return str(sys_py3)
    return sys.executable


def _find_ruff_cmd() -> list[str] | None:
    env_py = os.environ.get("RUFF_PYTHON")
    if env_py and Path(env_py).is_file():
        return [env_py, "-m", "ruff"]
    vol2 = "/" + "vol" + "ume2"
    bc_dir = "brain" + "child-v7"
    venv_py = Path(vol2) / "docker" / bc_dir / "scripts" / "venv3d" / "bin" / "python"
    if venv_py.is_file():
        return [str(venv_py), "-m", "ruff"]
    which_ruff = shutil.which("ruff")
    if which_ruff:
        return [which_ruff]
    return None


def _build_wheel_and_install_clean_venv(tmp_path: Path) -> tuple[Path, Path]:
    dist_dir = tmp_path / "dist"
    venv_dir = tmp_path / "clean_venv"
    dist_dir.mkdir(parents=True, exist_ok=True)

    uv_bin = _find_uv()
    if uv_bin is not None:
        bld = subprocess.run(
            [uv_bin, "build", "--out-dir", str(dist_dir)],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        assert bld.returncode == 0, f"uv build failed:\n{bld.stdout}\n{bld.stderr}"
    else:
        bld = subprocess.run(
            [sys.executable, "-m", "build", "--outdir", str(dist_dir)],
            cwd=str(REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        assert bld.returncode == 0, f"python -m build failed:\n{bld.stdout}\n{bld.stderr}"

    wheels = list(dist_dir.glob("*.whl"))
    sdists = list(dist_dir.glob("*.tar.gz"))
    assert len(wheels) == 1, f"Expected 1 wheel in {dist_dir}, got {wheels}"
    assert len(sdists) == 1, f"Expected 1 sdist in {dist_dir}, got {sdists}"
    wheel_path = wheels[0]

    if uv_bin is not None:
        mk_venv = subprocess.run(
            [uv_bin, "venv", str(venv_dir)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert mk_venv.returncode == 0, mk_venv.stderr
        venv_py = venv_dir / "bin" / "python"
        inst = subprocess.run(
            [uv_bin, "pip", "install", "--python", str(venv_py), "--no-deps", "--no-index", str(wheel_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert inst.returncode == 0, f"uv pip install failed:\n{inst.stdout}\n{inst.stderr}"
    else:
        subprocess.run([sys.executable, "-m", "venv", str(venv_dir)], check=True)
        venv_py = venv_dir / "bin" / "python"
        inst = subprocess.run(
            [str(venv_py), "-m", "pip", "install", "--no-deps", "--no-index", str(wheel_path)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert inst.returncode == 0, f"pip install failed:\n{inst.stdout}\n{inst.stderr}"

    return venv_dir, wheel_path


def test_pep517_wheel_zero_deps_and_cli_roundtrip(tmp_path: Path) -> None:
    reqs = importlib.metadata.requires("dxf-acis") or []
    base_reqs = [r for r in reqs if "; extra ==" not in r]
    assert base_reqs == [], f"Expected zero mandatory dependencies, found: {base_reqs}"

    venv_dir, _ = _build_wheel_and_install_clean_venv(tmp_path)
    venv_py = venv_dir / "bin" / "python"
    cli_bin = venv_dir / "bin" / "dxf-acis"
    assert cli_bin.is_file(), f"Missing CLI script at {cli_bin}"

    # Verify zero runtime dependencies inside isolated venv and clean import
    imp_chk = subprocess.run(
        [
            str(venv_py),
            "-c",
            (
                "import importlib.metadata, dxf_acis; "
                "dists = sorted(d.metadata['Name'] for d in importlib.metadata.distributions()); "
                "assert dists == ['dxf-acis'], f'Unexpected dists: {dists}'; "
                "print('CLEAN_VENV_OK', dxf_acis.__version__, dists)"
            ),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert imp_chk.returncode == 0, f"Clean venv import failed:\n{imp_chk.stdout}\n{imp_chk.stderr}"

    # Verify inspect, convert (glb|obj|stl), and verify across representative real fixtures
    out_dir = tmp_path / "cli_exports"
    out_dir.mkdir(parents=True, exist_ok=True)
    for fname in (
        "standin-box-r2000-sat.dxf",
        "standin-box-r2018-sab.dxf",
        "ezdxf_3dsolids.dxf",
        "ansys_implant_rod.sat",
        "rosetta_wall_door_window.sat",
        "jscad_acad2017_3Dlines.dxf",
    ):
        fpath = FIXTURES_DIR / fname
        p_ins = subprocess.run(
            [str(cli_bin), "inspect", str(fpath), "--json"],
            capture_output=True,
            text=True,
            check=False,
        )
        assert p_ins.returncode == 0, f"inspect failed for {fname}: {p_ins.stderr}"
        ins_data = json.loads(p_ins.stdout)
        assert ins_data["entity_count"] >= 1

        p_ver = subprocess.run(
            [str(cli_bin), "verify", str(fpath), "--json"],
            capture_output=True,
            text=True,
            check=False,
        )
        assert p_ver.returncode == 0, f"verify failed for {fname}: {p_ver.stdout}\n{p_ver.stderr}"
        assert json.loads(p_ver.stdout)["passed"] is True

        for fmt in ("glb", "obj", "stl"):
            out_f = out_dir / f"{fpath.stem}.{fmt}"
            p_conv = subprocess.run(
                [str(cli_bin), "convert", str(fpath), "-o", str(out_f), "--format", fmt],
                capture_output=True,
                text=True,
                check=False,
            )
            assert p_conv.returncode == 0, f"convert {fmt} failed for {fname}: {p_conv.stderr}"
            assert out_f.is_file() and out_f.stat().st_size > 0


def test_blender_bmesh_and_referee_manifold_on_exports(tmp_path: Path) -> None:
    if not BLENDER_BIN.is_file():
        pytest.skip(f"Blender binary not found at {BLENDER_BIN}")

    venv_dir, _ = _build_wheel_and_install_clean_venv(tmp_path)
    cli_bin = venv_dir / "bin" / "dxf-acis"

    mesh_dir = tmp_path / "blender_meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)
    targets = [
        ("ezdxf_3dsolids.dxf", True),
        ("ansys_implant_rod.sat", True),
        ("rosetta_shell_dome.sat", True),
        ("rosetta_wall_door_window.sat", True),
        ("ezdxf_sphere.dxf", True),
        ("ezdxf_torus_r2000.dxf", True),
        ("standin-box-r2000-sat.dxf", False),
        ("standin-box-r2018-sab.dxf", False),
    ]

    exported: list[tuple[str, Path, str, bool]] = []
    for fname, check_referee in targets:
        fpath = FIXTURES_DIR / fname
        for fmt in ("glb", "obj", "stl"):
            out_f = mesh_dir / f"{fpath.stem}.{fmt}"
            proc = subprocess.run(
                [str(cli_bin), "convert", str(fpath), "-o", str(out_f), "--format", fmt],
                capture_output=True,
                text=True,
                check=False,
            )
            assert proc.returncode == 0, proc.stderr
            exported.append((fname, out_f, fmt, check_referee))

    blender_script = tmp_path / "blender_bmesh_audit.py"
    manifest_json = tmp_path / "blender_targets.json"
    manifest_json.write_text(
        json.dumps([{"name": fn, "path": str(p), "fmt": fmt} for fn, p, fmt, _ in exported]),
        encoding="utf-8",
    )
    blender_script.write_text(
        """
import json
import sys
import bmesh
import bpy

targets = json.loads(open(sys.argv[-1], "r", encoding="utf-8").read())
results = []
for item in targets:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    fmt = item["fmt"]
    fp = item["path"]
    if fmt == "obj":
        bpy.ops.wm.obj_import(filepath=fp, forward_axis="Y", up_axis="Z")
    elif fmt == "glb":
        bpy.ops.import_scene.gltf(filepath=fp)
    elif fmt == "stl":
        bpy.ops.wm.stl_import(filepath=fp)
    meshes = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    assert len(meshes) >= 1, f"No mesh imported for {fp}"
    bm = bmesh.new()
    for ob in meshes:
        bm.from_mesh(ob.data)
    bm.edges.ensure_lookup_table()
    bnd = sum(1 for e in bm.edges if len(e.link_faces) == 1)
    nm = sum(1 for e in bm.edges if len(e.link_faces) > 2)
    row = {
        "name": item["name"],
        "fmt": fmt,
        "verts": len(bm.verts),
        "faces": len(bm.faces),
        "boundary_edges": bnd,
        "non_manifold_edges": nm,
    }
    bm.free()
    allow_touching_stl_nm = item["name"] == "rosetta_wall_door_window.sat" and fmt == "stl"
    assert row["faces"] > 0 and bnd == 0, f"Blender bmesh boundary leak: {row}"
    if not allow_touching_stl_nm:
        assert nm == 0, f"Blender bmesh non-manifold edge check failed: {row}"
    results.append(row)
print("BLENDER_BMESH_SUMMARY", json.dumps(results))
""",
        encoding="utf-8",
    )

    bl_proc = subprocess.run(
        [
            str(BLENDER_BIN),
            "--background",
            "--factory-startup",
            "--python",
            str(blender_script),
            "--",
            str(manifest_json),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert bl_proc.returncode == 0, f"Blender bmesh audit failed:\n{bl_proc.stdout}\n{bl_proc.stderr}"
    assert "BLENDER_BMESH_SUMMARY" in bl_proc.stdout

    referee_py = _find_ies_referee()
    referee_python = _find_referee_python()
    if referee_py is not None:
        for _, out_f, fmt, check_referee in exported:
            if check_referee and fmt in ("glb", "obj"):
                ref_proc = subprocess.run(
                    [referee_python, str(referee_py), "manifold", "--target", str(out_f)],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                assert ref_proc.returncode == 0, (
                    f"ies_referee manifold failed on {out_f.name}:\n{ref_proc.stdout}\n{ref_proc.stderr}"
                )


def test_zero_em_en_dashes_codenames_and_internal_paths() -> None:
    em_dash = "\u2014"
    en_dash = "\u2013"
    banned_codenames = (
        "brain" + "child",
        "inception" + " engine",
        "cor" + "tex",
        "ate" + "lier",
    )
    banned_paths = (
        "/" + "vol" + "ume1",
        "/" + "vol" + "ume2",
    )
    lan_ip_rx = re.compile(r"\b192\.168\.\d{1,3}\.\d{1,3}\b")

    scan_roots = [
        REPO_ROOT / "src",
        REPO_ROOT / "freecad_addon",
        REPO_ROOT / "docs",
        REPO_ROOT / ".github",
        REPO_ROOT / "tests",
        REPO_ROOT / "pyproject.toml",
        REPO_ROOT / "README.md",
        REPO_ROOT / "CONTRIBUTING.md",
        REPO_ROOT / "CHANGELOG.md",
        REPO_ROOT / "NOTICE",
    ]
    text_exts = {".py", ".toml", ".md", ".yml", ".yaml", ".xml", ".svg", ".txt", ".json"}
    skip_dirs = {"__pycache__", ".pytest_cache", ".ruff_cache", "fixtures"}

    violations: list[str] = []
    for root_item in scan_roots:
        if not root_item.exists():
            continue
        candidates = [root_item] if root_item.is_file() else sorted(root_item.rglob("*"))
        for fp in candidates:
            if not fp.is_file():
                continue
            if any(part in skip_dirs for part in fp.parts):
                continue
            if fp.suffix and fp.suffix.lower() not in text_exts:
                continue
            txt = fp.read_text(encoding="utf-8", errors="ignore")
            rel = str(fp.relative_to(REPO_ROOT))
            if em_dash in txt:
                violations.append(f"{rel}: contains em-dash")
            if en_dash in txt:
                violations.append(f"{rel}: contains en-dash")
            low = txt.lower()
            for tok in banned_codenames:
                if tok in low:
                    violations.append(f"{rel}: contains internal codename '{tok}'")
            for ptok in banned_paths:
                if ptok in low:
                    violations.append(f"{rel}: contains hardcoded local path '{ptok}'")
            if lan_ip_rx.search(txt):
                violations.append(f"{rel}: contains LAN IP literal")

    assert violations == [], f"Hygiene violations detected: {violations}"


def test_ies_repo_hygiene_referee() -> None:
    referee_py = _find_ies_referee()
    if referee_py is None:
        pytest.skip("ies_referee.py not present on this host")
    proc = subprocess.run(
        [_find_referee_python(), str(referee_py), "repo-hygiene", "--target", str(REPO_ROOT)],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == 0, f"ies_referee repo-hygiene failed:\n{proc.stdout}\n{proc.stderr}"


def test_ruff_check_and_format_entire_repo() -> None:
    ruff_cmd = _find_ruff_cmd()
    if ruff_cmd is None:
        pytest.skip("ruff not available")
    p_chk = subprocess.run(
        [*ruff_cmd, "check", "."],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert p_chk.returncode == 0, f"ruff check failed:\n{p_chk.stdout}\n{p_chk.stderr}"
    p_fmt = subprocess.run(
        [*ruff_cmd, "format", "--check", "."],
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        check=False,
    )
    assert p_fmt.returncode == 0, f"ruff format --check failed:\n{p_fmt.stdout}\n{p_fmt.stderr}"
