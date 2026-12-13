# Changelog

All notable changes to `dxf-acis` are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.1.0] - 2026-12-13

### Added
- AOUSD manifold provenance validation vectors (`docs/aousd-validation-vectors.json`) and test suite (`tests/test_aousd_manifold_provenance.py`) verifying SHA-256 fixture provenance, closed watertight manifold topology, Euler characteristic invariants, and GLB binary export.

## [0.1.0] - 2026-11-22 (Private Release Candidate)

### Added
- Clean-room LGPL-2.1-or-later core library (`src/dxf_acis/`) with zero mandatory third-party dependencies.
- DXF ACIS extraction (`mesh.py`):
  - Legacy AutoCAD R2000-R2012 obfuscated SAT in group codes `3` / `1` (including `^ ` escaping).
  - AutoCAD R2013-R2024 binary SAB (`ACIS BinaryFile`, `ASM BinaryFile4`) in `SECTION ACDSDATA` (`ASM_Data` via handle `5` <-> `320`) and inline group `310`.
  - Standalone `.sat` and `.sab` loading (`load_acis_models`), `BLOCKS` discovery, and `INSERT` placement transforms.
  - Watertight manifold tessellation across analytic planes, cylinders, cones, spheres, tori, and NURBS surfaces, plus binary STL, Wavefront OBJ, and binary glTF 2.0 (`.glb`) exporters.
- Exact Cox-de Boor rational/non-rational NURBS curve, surface, and 2D pcurve evaluator (`nurbs.py`) with global `{ ref N }` subtype table resolution and Gauss-Newton UV inversion.
- Native FreeCAD `Part` OpenCASCADE B-Rep builder (`freecad_brep.py`) producing editable `Part::Feature` solids and surfaces inside FreeCAD without `cadquery-ocp`.
- Standalone OpenCASCADE (`cadquery-ocp`) B-Rep builder and STEP exporter (`occt_brep.py`).
- Pure stdlib CLI (`dxf-acis inspect`, `dxf-acis convert`, `dxf-acis verify`).
- Drop-in FreeCAD Addon Manager module (`freecad_addon/`) with `package.xml`, headless-safe `Init.py` / `InitGui.py`, SVG icon, and `importACISDXF.py`.
- GitHub Actions CI matrix (Python 3.10, 3.11, 3.12) and maintainer handoff guide (`docs/MAINTAINER_HANDOFF.md`).
