# Maintainer Handoff Guide (`dxf-acis`)

Prepared for repository maintainers (Justin & Paul) to inspect, verify, package, and release `dxf-acis` cleanly.

## 1. Repository Architecture Map

```text
dxf-acis/
|-- pyproject.toml                  # PEP 621 hatchling config, zero runtime deps, extras: [brep], [dev]
|-- LICENSE                         # GNU Lesser General Public License v2.1
|-- NOTICE                          # Clean-room provenance & MIT/Apache-2.0 fixture attributions
|-- README.md                       # Public user & developer documentation
|-- CONTRIBUTING.md                 # Clean-room policy, dev setup, style rules
|-- CHANGELOG.md                    # Release notes (0.1.0 private RC)
|-- .github/workflows/ci.yml        # Python 3.10/3.11/3.12 lint, pytest, wheel build & smoke CI
|-- src/dxf_acis/
|   |-- __init__.py                 # Public package exports & __version__
|   |-- nurbs.py                    # Pure-Python ACIS subtype table, bs3_curve/bs3_surface/pcurve, Cox-de Boor, UV inversion
|   |-- mesh.py                     # DXF SAT/SAB & standalone SAT/SAB parser, B-Rep mesher, OBJ/STL/GLB exporters
|   |-- occt_brep.py                # Standalone OpenCASCADE (cadquery-ocp) B-Rep builder & STEP exporter
|   |-- freecad_brep.py             # Native FreeCAD Part (OpenCASCADE) B-Rep builder (zero cadquery-ocp)
|   `-- cli.py                      # Pure stdlib argparse CLI: inspect, convert, verify
|-- freecad_addon/
|   |-- package.xml                 # FreeCAD Addon Manager v1.1 manifest (ACIS_DXF_Importer)
|   |-- Init.py                     # Headless-safe file type registration (.dxf, .sat, .sab)
|   |-- InitGui.py                  # GUI command ACIS_ImportDXF3DSolids & ACISImporterWorkbench (guarded for headless)
|   |-- importACISDXF.py            # FreeCAD open() / insert() handler with sibling/bundled src path discovery
|   `-- Resources/icons/dxf_acis.svg
|-- tests/
|   |-- fixtures/                   # 23 MIT/Apache-2.0 real AutoCAD, Revit, Rosetta, Spatial SAT/DXF fixtures + MANIFEST.json
|   |-- test_core_and_cli.py        # Core parser, mesher, synthetic + 23 real fixtures, STL/OBJ/GLB, and CLI tests
|   |-- test_freecad_headless.py    # End-to-end headless FreeCAD 1.1.4 Add-on & Part B-Rep verification
|   |-- test_occt_step_parity.py    # Standalone OCP OpenCASCADE BRepCheck_Analyzer & STEP parity tests
|   `-- test_packaging_and_hygiene.py # PEP 517 wheel clean-venv smoke test, Blender bmesh check, ruff & hygiene audit
`-- docs/
    `-- MAINTAINER_HANDOFF.md       # This document
```

### Key Architectural Invariants

1. **Zero-dependency core**: `nurbs.py`, `mesh.py`, and `cli.py` use only the Python standard library. Do not add `numpy`, `scipy`, `ezdxf`, or `OCP` as mandatory dependencies in `pyproject.toml`.
2. **Lazy optional engine imports**: `FreeCAD`, `Part`, `Mesh` in `freecad_brep.py` and `OCP.*` in `occt_brep.py` are imported inside functions so importing `dxf_acis` never fails in lightweight environments.
3. **Dual B-Rep strategy**:
   - Inside FreeCAD (`freecad_brep.py` + `freecad_addon/`): uses FreeCAD's built-in `Part` module directly, avoiding `cadquery-ocp` wheel conflicts and producing editable `Part::Feature` solids.
   - Outside FreeCAD (`occt_brep.py`): uses `cadquery-ocp` (`[brep]` extra) for headless `BRepCheck_Analyzer` validation and `STEP` export.
4. **Clean-room LGPL-2.1 boundary**: Never copy or reference GPL-2.0/GPL-3.0 DXF/ACIS parsers (e.g., GNU LibreDWG, InventorLoader) or proprietary Autodesk/Spatial SDK headers.

## 2. One-Command Local Verification

Run these from the repository root (`dxf-acis/`).

### A. Pure Python Core, CLI & Lint Checks

```bash
ruff check src tests freecad_addon && ruff format --check src tests freecad_addon && pytest -v tests/test_core_and_cli.py
```

### B. Clean-Room Wheel Build & Zero-Dep CLI Smoke Test

```bash
python -m build --wheel --outdir dist && python -m venv .venv-smoke && .venv-smoke/bin/pip install --no-deps dist/*.whl && .venv-smoke/bin/dxf-acis verify tests/fixtures/ezdxf_3dsolids.dxf --json
```

### C. Headless FreeCAD 1.1.4 Native B-Rep & Add-on Gauntlet

Using an extracted FreeCAD 1.1.4 AppImage (`squashfs-root`):

```bash
FREECAD_ROOT=/path/to/FreeCAD_1.1.4/squashfs-root
LD_LIBRARY_PATH="$FREECAD_ROOT/usr/lib" "$FREECAD_ROOT/usr/bin/freecadcmd" tests/test_freecad_headless.py
```

Or via pytest when `FREECADCMD` is set:

```bash
FREECADCMD="$FREECAD_ROOT/usr/bin/freecadcmd" pytest -v tests/test_freecad_headless.py
```

### D. Standalone OpenCASCADE (`OCP`) STEP Parity Tests

In an environment with `cadquery-ocp` installed (e.g., a CAD kernel container or `.venv` with `pip install -e ".[brep,dev]"`):

```bash
pytest -v tests/test_occt_step_parity.py
```

### E. Blender Mesh Manifold Cross-Check

When Blender is installed (`blender --background`), `tests/test_packaging_and_hygiene.py` exports `.glb`, `.obj`, and `.stl` files and verifies `0` boundary edges and `0` non-manifold edges independently via `bmesh`:

```bash
pytest -v tests/test_packaging_and_hygiene.py
```

## 3. Known Edge Cases & Technical Roadmap

| Area | Current Behavior | Notes / Future Enhancement |
| :--- | :--- | :--- |
| Elliptical `cone-surface` | Watertight in `mesh.py`; skipped in `freecad_brep.py` / `occt_brep.py` with warning (falls back to mesh if shape empty). | Can be built in OCCT via `Geom_BSplineSurface` or non-uniform scaling transform of a unit circular cone. |
| Multi-lump boolean-trimmed SAT (`rosetta_cyl_subtract_sphere.sat`, `tbc_revit_solid.sat`) | Reconstructs valid `Part::Feature` / `TopoDS_Shape` shells (`is_valid_brep=True`) with `is_solid=False`. | Improve multi-shell sewing and trimmed spherical/NURBS loop closure using explicit `pcurve` 2D trims in OCCT/Part. |
| DXF `REGION` / `EXTRUDEDSURFACE` / `SURFACE` | Explicitly marked open sheets (`is_double_sided` / single-face trimmed surfaces) and imported as valid open `Part::Feature` faces. | Support `REVOLVEDSURFACE`, `SWEPTSURFACE`, and `LOFTEDSURFACE` fixture expansion as more real samples are collected. |
| FreeCAD Addon Manager packaging | `freecad_addon/importACISDXF.py` auto-discovers sibling `src/dxf_acis/` or bundled `dxf_acis/`. | Before Addon Manager submission, either bundle `dxf_acis/` inside `freecad_addon/` or declare `dxf-acis` via `metadata.txt` / PyPI dependency once published. |
| Upstream FreeCAD PR | Core library is already `LGPL-2.1-or-later` and zero-dependency. | Can be proposed either as an Addon Manager workbench first or integrated into FreeCAD `Mod/Draft/importDXF.py` (`3DSOLID` hook). |

## 4. Public Release Checklist (When Justin & Paul Decide to Publish)

This repository is intentionally staged **privately/locally**. Do not execute these steps until ready for public release:

1. **Metadata & URLs**:
   - Update `pyproject.toml` `[project.urls]` (`Homepage`, `Repository`, `Issues`) and `authors` / `maintainers`.
   - Update `freecad_addon/package.xml` `<maintainer email="...">` and `<url type="repository">`.
   - Tag `CHANGELOG.md` release date and version (`0.1.0`).
2. **Pre-Publish Verification**:
   - Confirm `git status` is clean (no `.venv`, `dist/`, `.tools/`, or untracked artifacts).
   - Run full `ruff check`, `ruff format --check`, `pytest -v`, `freecadcmd tests/test_freecad_headless.py`, and `OCCT` STEP parity tests.
   - Verify `LICENSE` (LGPL-2.1) and `NOTICE` (23 fixtures in `tests/fixtures/MANIFEST.json`) match every file in `tests/fixtures/`.
3. **Create Public GitHub Repository**:
   - Push `main` branch and tag `v0.1.0`.
   - Confirm `.github/workflows/ci.yml` passes green on Python 3.10, 3.11, and 3.12.
4. **Publish to PyPI**:
   - Build fresh `sdist` and `wheel`: `python -m build --outdir dist`.
   - Test on TestPyPI first (`twine upload --repository testpypi dist/*`) and verify `pip install` in a clean virtualenv.
   - Upload to PyPI (`twine upload dist/*`) or configure GitHub Trusted Publishing (OIDC).
5. **Register in FreeCAD Addons**:
   - Ensure `freecad_addon/` either vendors `dxf_acis` or references the PyPI `dxf-acis` package in `package.xml` (`<depend type="python">dxf-acis</depend>`).
   - Open a PR against `FreeCAD/FreeCAD-addons` adding `ACIS_DXF_Importer` pointing to the repository and `freecad_addon` subdirectory.
