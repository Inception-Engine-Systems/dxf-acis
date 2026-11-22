# SPDX-License-Identifier: LGPL-2.1-or-later
"""FreeCAD file importer entrypoint for DXF 3DSOLID/SURFACE and ACIS SAT/SAB."""

from __future__ import annotations

import os
import sys
from pathlib import Path
from typing import Any


def _ensure_dxf_acis_on_path() -> None:
    """Locate bundled dxf_acis/ or sibling src/dxf_acis/ when loaded from Mod/."""
    addon_dir = Path(__file__).resolve().parent
    candidates = [
        addon_dir,
        addon_dir / "src",
        addon_dir.parent / "src",
    ]
    for cand in candidates:
        if (cand / "dxf_acis" / "__init__.py").is_file():
            s = str(cand)
            if s not in sys.path:
                sys.path.insert(0, s)
            return


def open(filename: str) -> Any:
    """Create a new FreeCAD document and import ACIS geometry from filename."""
    import FreeCAD

    _ensure_dxf_acis_on_path()
    from dxf_acis.freecad_brep import import_acis_file_into_freecad

    doc_name = os.path.splitext(os.path.basename(filename))[0] or "ACIS_Import"
    doc = FreeCAD.newDocument(doc_name)
    import_acis_file_into_freecad(doc, filename, mode="brep", include_blocks=True, resolve_inserts=True)
    doc.recompute()
    return doc


def insert(filename: str, docname: str) -> Any:
    """Insert ACIS geometry from filename into an existing FreeCAD document."""
    import FreeCAD

    _ensure_dxf_acis_on_path()
    from dxf_acis.freecad_brep import import_acis_file_into_freecad

    doc = FreeCAD.getDocument(docname) if docname else None
    if doc is None:
        doc = FreeCAD.ActiveDocument
    if doc is None:
        doc_name = os.path.splitext(os.path.basename(filename))[0] or "ACIS_Import"
        doc = FreeCAD.newDocument(doc_name)

    import_acis_file_into_freecad(doc, filename, mode="brep", include_blocks=True, resolve_inserts=True)
    doc.recompute()
    return doc
