# Contributing to dxf-acis

Thank you for helping improve `dxf-acis`. Because this library is intended to be upstream-compatible with LGPL-2.1-or-later CAD tools such as FreeCAD, clean-room licensing hygiene is strict.

## Clean-Room Policy

1. **License compatibility**: All contributions must be original work compatible with `LGPL-2.1-or-later`.
2. **Prohibited sources**: Do not copy, translate, or derive code from GPL-2.0-only or GPL-3.0-only DXF/ACIS/DWG codebases (such as GNU LibreDWG or InventorLoader), nor from proprietary Autodesk/Spatial SDK headers or binaries.
3. **Permitted references**: Public file-format specifications, MIT/Apache-2.0/BSD-licensed sample fixtures, and clean empirical inspection of public CAD test files are permitted.
4. **Fixture provenance**: Every test fixture added under `tests/fixtures/` must record its upstream repository, permissive license, commit or URL, and SHA-256 checksum in `tests/fixtures/MANIFEST.json`.

## Development Setup

```bash
python -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
```

Optional OpenCASCADE `OCP` B-Rep and STEP support:

```bash
pip install -e ".[brep,dev]"
```

## Verification Checks

Run all formatting, linting, and unit tests before opening a pull request:

```bash
ruff check src tests freecad_addon
ruff format --check src tests freecad_addon
pytest -v tests/test_core_and_cli.py
```

If you have FreeCAD 1.1+ installed locally, also verify the native FreeCAD Add-on and `Part` B-Rep path:

```bash
freecadcmd tests/test_freecad_headless.py
```

## Code Style

- Python >= 3.10 with `from __future__ import annotations` and explicit type annotations.
- Line length limit: 120 characters (enforced by `ruff`).
- Include `# SPDX-License-Identifier: LGPL-2.1-or-later` at the top of every source file.
- Keep `src/dxf_acis/mesh.py`, `src/dxf_acis/nurbs.py`, and `src/dxf_acis/cli.py` free of mandatory third-party imports; keep `FreeCAD`, `Part`, `Mesh`, and `OCP` imports lazy inside functions so the core package stays zero-dependency.
