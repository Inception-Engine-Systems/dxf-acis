# SPDX-License-Identifier: LGPL-2.1-or-later
"""GUI initialization for ACIS_DXF_Importer (safely guarded for headless runs)."""

from __future__ import annotations

import os

import FreeCAD

if getattr(FreeCAD, "GuiUp", False):
    import FreeCADGui

    def _icon_path() -> str:
        mod_dir = os.path.dirname(os.path.abspath(__file__))
        return os.path.join(mod_dir, "Resources", "icons", "dxf_acis.svg")

    class ACISImportCommand:
        """Open a file picker and import DXF 3DSOLID or ACIS SAT/SAB geometry."""

        def GetResources(self) -> dict[str, str]:
            return {
                "Pixmap": _icon_path(),
                "MenuText": "Import ACIS DXF / SAT / SAB",
                "ToolTip": "Import DXF 3DSOLID/SURFACE (SAT/SAB) or ACIS SAT/SAB files as native Part B-Rep solids",
            }

        def IsActive(self) -> bool:
            return True

        def Activated(self) -> None:
            try:
                from PySide6 import QtWidgets  # type: ignore[import-not-found]
            except ImportError:
                from PySide2 import QtWidgets  # type: ignore[import-not-found]

            parent = FreeCADGui.getMainWindow()
            filepath, _ = QtWidgets.QFileDialog.getOpenFileName(
                parent,
                "Import ACIS DXF / SAT / SAB",
                "",
                "ACIS CAD Files (*.dxf *.DXF *.sat *.SAT *.sab *.SAB);;All Files (*)",
            )
            if not filepath:
                return

            import importACISDXF

            doc = FreeCAD.ActiveDocument
            if doc is None:
                importACISDXF.open(filepath)
            else:
                importACISDXF.insert(filepath, doc.Name)
            if FreeCAD.ActiveDocument is not None:
                FreeCAD.ActiveDocument.recompute()
                if FreeCADGui.ActiveDocument is not None:
                    FreeCADGui.SendMsgToActiveView("ViewFit")

    class ACISImporterWorkbench(FreeCADGui.Workbench):
        """Lightweight workbench exposing the ACIS DXF/SAT/SAB importer command."""

        MenuText = "ACIS DXF Importer"
        ToolTip = "Clean-room ACIS SAT/SAB and DXF 3DSOLID B-Rep importer"
        Icon = _icon_path()

        def Initialize(self) -> None:
            self.appendToolbar("ACIS Importer", ["ACIS_ImportDXF3DSolids"])
            self.appendMenu("ACIS Importer", ["ACIS_ImportDXF3DSolids"])

        def GetClassName(self) -> str:
            return "Gui::PythonWorkbench"

    FreeCADGui.addCommand("ACIS_ImportDXF3DSolids", ACISImportCommand())
    FreeCADGui.addWorkbench(ACISImporterWorkbench())
