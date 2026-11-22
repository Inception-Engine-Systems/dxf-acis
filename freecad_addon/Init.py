# SPDX-License-Identifier: LGPL-2.1-or-later
"""Headless-safe FreeCAD initialization for ACIS_DXF_Importer."""

import FreeCAD

FreeCAD.addImportType("ACIS DXF 3D Solids (*.dxf *.DXF)", "importACISDXF")
FreeCAD.addImportType("ACIS SAT/SAB (*.sat *.sab *.SAT *.SAB)", "importACISDXF")
