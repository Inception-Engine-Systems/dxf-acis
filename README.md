# dxf-acis

[![GitHub Marketplace](https://img.shields.io/badge/Marketplace-DXF_ACIS_3DSOLID_Manifold_Verifier-4a6f84?style=flat-square&logo=githubactions&logoColor=white)](https://github.com/marketplace/actions/dxf-acis-3dsolid-manifold-verifier) [![Live 3D Solid Inspector](https://img.shields.io/badge/Browser_Demo-3DSOLID_%26_ACIS_3D_Inspector-1c7352?style=flat-square)](https://inception-engine-systems.github.io/dxf-acis/) [![License](https://img.shields.io/badge/License-LGPL_2.1+-162026?style=flat-square)](LICENSE)

Clean-room, zero-dependency, `LGPL-2.1-or-later` Python library, CLI, and native FreeCAD Add-on for importing and reconstructing Autodesk DXF `3DSOLID` / `REGION` / `BODY` / `SURFACE` entities (both obfuscated ASCII `.sat` and binary `.sab` payloads) as well as standalone Spatial ACIS `.sat` and `.sab` files.

- **GitHub Actions Marketplace:** https://github.com/marketplace/actions/dxf-acis-3dsolid-manifold-verifier (`uses: Inception-Engine-Systems/dxf-acis@v0.1.0`)
- **Live Browser 3DSOLID & ACIS Inspector (Zero Login, 100% Client-Side):** https://inception-engine-systems.github.io/dxf-acis/
- **Zero-Clone Terminal Run (`uvx`):** `uvx --from git+https://github.com/Inception-Engine-Systems/dxf-acis dxf-acis inspect drawing.dxf`

## Why dxf-acis Exists

Most open-source DXF tools skip embedded ACIS `3DSOLID` entities completely, while existing ACIS-capable projects are either GPL-2.0/GPL-3.0 licensed (incompatible with LGPL-2.1-or-later CAD cores such as FreeCAD) or rely on proprietary SDKs. `dxf-acis` is built from scratch in pure Python under `LGPL-2.1-or-later` and reconstructs:

1. **Native smooth OpenCASCADE B-Rep solids** directly inside FreeCAD 1.1+ using FreeCAD's built-in `Part` module (`Part::Feature`), with zero `cadquery-ocp` dependency.
2. **Standalone OpenCASCADE B-Rep & STEP exports** via optional `cadquery-ocp` (`pip install "dxf-acis[brep]"`).
3. **Zero-dependency watertight manifold triangle meshes** (`.glb`, `.obj`, `.stl`) using only the Python 3.10+ standard library.

## Clean-Room License Comparison

| Project / Approach | License | DXF Obfuscated SAT | DXF Binary ACDSDATA SAB | Native Smooth B-Rep | Zero Mandatory Deps | LGPL-2.1 Upstream Safe |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **dxf-acis** | **LGPL-2.1-or-later** | Yes (R2000-R2012) | Yes (R2013-R2024) | Yes (FreeCAD `Part` & `OCP`) | Yes (core & mesh) | **Yes** |
| FreeCAD built-in Draft DXF | LGPL-2.1-or-later | Skips 3DSOLID | Skips 3DSOLID | No | No | Yes |
| ezdxf | MIT | Extracts SAT only | Extracts raw SAB only | No B-Rep builder | Partial | Yes (read only) |
| InventorLoader | GPL-2.0-or-later | Partial | Partial | FreeCAD | No | No (GPL-2.0 copyleft) |
| GNU LibreDWG | GPL-3.0-or-later | DWG focus | DWG focus | N/A | C library | No (GPL-3.0 copyleft) |
| ODA / Spatial ACIS SDK | Proprietary | Yes | Yes | Yes | Commercial SDK | No |

## Quickstart: Installation & CLI

```bash
pip install dxf-acis
```

For standalone OpenCASCADE `STEP` export outside FreeCAD:

```bash
pip install "dxf-acis[brep]"
```

For a constrained Delaunay triangulation of trimmed faces in the mesh route (without it, holes are bridged and the
faces ear-clipped, with the same accuracy on the test fixtures):

```bash
pip install "dxf-acis[mesh]"
```

Inspect any `.dxf`, `.sat`, or `.sab` file:

```bash
dxf-acis inspect drawing.dxf
dxf-acis inspect drawing.dxf --json
```

Convert to watertight binary `.stl`, `.obj`, `.glb`, or parametric `.step` (with `[brep]` extra):

```bash
dxf-acis convert drawing.dxf -o model.glb
dxf-acis convert drawing.dxf -o model.stl --segments 48
dxf-acis convert part.sat -o part.step --format step
```

Verify watertight manifold integrity and signed volume:

```bash
dxf-acis verify drawing.dxf --json
```

Useful flags on `inspect` and `convert`:
- `--include-blocks` / `--no-include-blocks`: include ACIS bodies defined inside DXF `BLOCKS` sections (default: enabled).
- `--resolve-inserts` / `--no-resolve-inserts`: instantiate `INSERT` block placements in `ENTITIES` (default: enabled).
- `--segments N`: angular discretization segments for curved mesh exports (default: `32`).

## Quickstart: Python API

### Zero-dependency mesh & ACIS inspection

```python
from dxf_acis import dxf_to_acis_meshes, export_glb, export_stl, load_acis_models

models = load_acis_models("drawing.dxf", include_blocks=True, resolve_inserts=True)
for item in models:
    print(item.name, item.entity_type, item.source_format, len(item.model.records))

meshes = dxf_to_acis_meshes("drawing.dxf", angular_segments=32)
for mesh in meshes:
    print(mesh.name, mesh.diagnostics.is_watertight_manifold, mesh.diagnostics.signed_volume_mm3)
    export_glb(mesh, f"out/{mesh.name}.glb")
    export_stl(mesh, f"out/{mesh.name}.stl")
```

### Native FreeCAD `Part` B-Rep API (no `cadquery-ocp` required)

```python
import FreeCAD
from dxf_acis.freecad_brep import import_acis_file_into_freecad

doc = FreeCAD.newDocument("ImportedACIS")
objects = import_acis_file_into_freecad(
    doc,
    "drawing.dxf",
    mode="brep",  # "brep", "mesh", or "both"
    include_blocks=True,
    resolve_inserts=True,
)
doc.recompute()
```

### Standalone OpenCASCADE (`OCP`) B-Rep & STEP API

```python
from dxf_acis import dxf_to_occt_shapes, export_step

results = dxf_to_occt_shapes("drawing.dxf")
export_step(results, "assembly.step")
```

## FreeCAD Add-on Installation (`freecad_addon/`)

The `freecad_addon/` directory is structured as a standard FreeCAD Addon Manager package (`ACIS_DXF_Importer`).

### Drop-in local installation

Copy `freecad_addon/` into your FreeCAD user `Mod/` folder as `ACIS_DXF_Importer/`, and include `src/dxf_acis/` inside it (or keep the repo's `src/` directory adjacent if symlinking):

```bash
# Example on Linux
MOD_DIR="$HOME/.local/share/FreeCAD/Mod/ACIS_DXF_Importer"
mkdir -p "$MOD_DIR"
cp -r freecad_addon/* "$MOD_DIR/"
cp -r src/dxf_acis "$MOD_DIR/dxf_acis"
```

Once installed:
- **GUI**: Use **File -> Import** and select `ACIS DXF 3D Solids (*.dxf)` or `ACIS SAT/SAB (*.sat *.sab)`, or switch to the **ACIS DXF Importer** workbench and click **Import ACIS DXF / SAT / SAB**.
- **Headless (`freecadcmd`)**: `Init.py` automatically registers `importACISDXF` for `.dxf`, `.sat`, and `.sab` without touching Qt or `FreeCADGui`.

## Supported ACIS & DXF Formats

- **DXF payloads**:
  - AutoCAD R2000-R2012 obfuscated SAT in group codes `3` / `1` (including `^ ` escaping for `'A'`).
  - AutoCAD R2013-R2024 binary SAB (`ACIS BinaryFile`, `ASM BinaryFile4`) stored in `SECTION ACDSDATA` (`ASM_Data` linked via handle `5` <-> `320`) and inline group `310`.
  - DXF entity types: `3DSOLID`, `REGION`, `BODY`, `SURFACE`, `EXTRUDEDSURFACE`, `REVOLVEDSURFACE`, `SWEPTSURFACE`, `LOFTEDSURFACE`, `PLANESURFACE`.
  - `BLOCKS` definitions and `INSERT` block placements (translation, scale, Z-rotation, reflection).
- **Standalone ACIS**:
  - ASCII `.sat` (ACIS v400 through v2800 and Autodesk ASM v20800-v23100+).
  - Binary `.sab` (`ACIS BinaryFile` and `ASM BinaryFile4`).
- **Analytic & NURBS Geometry**:
  - Planar faces with outer boundaries and arbitrary inner hole loops.
  - Cylinders, circular cones, pointed cones (degenerate apex loops), spheres, trimmed spheres, tori, and two-ring toroidal pipe elbows.
  - Rational (`nurbs`) and non-rational (`nubs`) B-spline curves (`intcurve-curve`), surfaces (`spline-surface` including `exactsur`, `sumsur`, `skinsur`, `cyl_spl_sur`), and 2D parameter-space `pcurve` trims (`exppc` / `exp_par_cur`) with global `{ ref N }` subtype resolution.
  - Body transforms (`transform` records including rotation, translation, scaling, reflection, and binary SAB `0x12` verbatim transforms) plus header unit scaling (`units_scale_mm`).

## Honest Current Boundaries

- **Elliptical cones**: Elliptical `cone-surface` faces are supported in the watertight mesher (`mesh.py`), while the B-Rep builders (`freecad_brep.py` and `occt_brep.py`) skip non-circular cones with a diagnostic warning and fall back to mesh in `import_acis_file_into_freecad(..., mode="brep")` if the resulting B-Rep shape is incomplete.
- **Certain multi-lump / boolean-trimmed industrial SAT bodies**: Complex multi-shell boolean-trimmed bodies (such as some Revit or Vectorworks multi-lump exports) may reconstruct as valid open `Shell` / `Compound` `Part::Feature` faces (`is_valid_brep=True`, `is_solid=False`) rather than a closed `Solid` when seam tolerances or missing pcurve trims prevent full shell closure.
- **2D DXF entities**: Non-ACIS 2D DXF entities (`LINE`, `ARC`, `POLYLINE`, `LWPOLYLINE`, `3DFACE`) are intentionally ignored; use FreeCAD's built-in Draft DXF importer alongside `dxf-acis` if 2D drafting layers are also needed.
- **Write support**: `dxf-acis` currently focuses on reading, inspecting, tessellating, and converting ACIS payloads; it does not author DXF files from scratch.

## License

`LGPL-2.1-or-later`. See [LICENSE](LICENSE) and [NOTICE](NOTICE) for clean-room provenance and third-party test fixture attribution.
