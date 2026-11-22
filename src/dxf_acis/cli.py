# SPDX-License-Identifier: LGPL-2.1-or-later
"""Pure stdlib CLI for inspecting, converting, and verifying DXF/SAT/SAB ACIS geometry."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from .mesh import (
    dxf_to_acis_meshes,
    export_glb,
    export_obj,
    export_stl,
    load_acis_models,
    merge_meshes,
    tessellate_acis_model,
)
from .occt_brep import dxf_to_occt_shapes, export_step


def _bbox_stats(vertices: list[tuple[float, float, float]]) -> tuple[list[float], list[float], list[float]]:
    if not vertices:
        return [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
    xs = [v[0] for v in vertices]
    ys = [v[1] for v in vertices]
    zs = [v[2] for v in vertices]
    bmin = [round(min(xs), 6), round(min(ys), 6), round(min(zs), 6)]
    bmax = [round(max(xs), 6), round(max(ys), 6), round(max(zs), 6)]
    size = [round(bmax[i] - bmin[i], 6) for i in range(3)]
    return bmin, bmax, size


def _inspect_payload(path: Path, include_blocks: bool, resolve_inserts: bool) -> dict[str, Any]:
    loaded = load_acis_models(path, include_blocks=include_blocks, resolve_inserts=resolve_inserts)
    meshes = dxf_to_acis_meshes(
        path,
        angular_segments=32,
        include_blocks=include_blocks,
        resolve_block_inserts=resolve_inserts,
    )
    items: list[dict[str, Any]] = []
    for lm, mesh in zip(loaded, meshes):
        d = mesh.diagnostics
        bmin, bmax, size = _bbox_stats(mesh.vertices)
        body_count = sum(1 for r in lm.model.records.values() if r.entity_type == "body")
        items.append(
            {
                "name": mesh.name,
                "entity_type": mesh.entity_type,
                "source_format": mesh.source_format,
                "section": mesh.section,
                "handle": mesh.handle,
                "block_name": lm.block_name,
                "acis_version": lm.model.header.version,
                "product_id": lm.model.header.product_id,
                "units_scale_mm": lm.model.header.units_scale_mm,
                "record_count": len(lm.model.records),
                "body_count": body_count,
                "vertex_count": d.vertex_count,
                "face_count": d.face_count,
                "boundary_edges": d.boundary_edges,
                "non_manifold_edges": d.non_manifold_edges,
                "euler_chi": d.euler_chi,
                "is_watertight_manifold": d.is_watertight_manifold,
                "is_open_sheet": d.is_open_sheet,
                "signed_volume_mm3": round(d.signed_volume_mm3, 6),
                "bbox_min_mm": bmin,
                "bbox_max_mm": bmax,
                "size_mm": size,
                "warnings": mesh.warnings,
            }
        )
    return {
        "file": str(path),
        "entity_count": len(items),
        "entities": items,
    }


def _cmd_inspect(args: argparse.Namespace) -> int:
    path = Path(args.file)
    if not path.is_file():
        print(f"Error: file not found: {path}", file=sys.stderr)
        return 2
    payload = _inspect_payload(path, include_blocks=args.include_blocks, resolve_inserts=args.resolve_inserts)
    if args.json:
        print(json.dumps(payload, indent=2))
    else:
        print(f"File: {payload['file']} ({payload['entity_count']} ACIS entities)")
        for ent in payload["entities"]:
            status = (
                "WATER-TIGHT" if ent["is_watertight_manifold"] else ("OPEN-SHEET" if ent["is_open_sheet"] else "OPEN")
            )
            sz = ent["size_mm"]
            print(
                f"  - {ent['name']} [{ent['entity_type']} | {ent['source_format']} | {ent['section']}] "
                f"status={status} V={ent['vertex_count']} F={ent['face_count']} chi={ent['euler_chi']} "
                f"vol={ent['signed_volume_mm3']:.3f} mm3 size=({sz[0]:.3f}, {sz[1]:.3f}, {sz[2]:.3f})"
            )
            if ent["warnings"]:
                print(f"    warnings: {ent['warnings']}")
    return 0


def _cmd_convert(args: argparse.Namespace) -> int:
    in_path = Path(args.file)
    out_path = Path(args.out)
    if not in_path.is_file():
        print(f"Error: file not found: {in_path}", file=sys.stderr)
        return 2

    fmt = args.format.lower() if args.format else out_path.suffix.lower().lstrip(".")
    if fmt not in ("glb", "obj", "stl", "step"):
        print(
            f"Error: unsupported or missing output format '{fmt}' (expected glb, obj, stl, or step).",
            file=sys.stderr,
        )
        return 2

    if fmt == "step":
        try:
            shapes = dxf_to_occt_shapes(
                in_path,
                include_blocks=args.include_blocks,
                resolve_inserts=args.resolve_inserts,
            )
            written = export_step(shapes, out_path)
        except Exception as exc:  # noqa: BLE001
            print(f"Error exporting STEP: {exc}", file=sys.stderr)
            return 1
        print(f"Exported {len(shapes)} B-Rep shape(s) to {written}")
        return 0

    meshes = dxf_to_acis_meshes(
        in_path,
        angular_segments=args.segments,
        include_blocks=args.include_blocks,
        resolve_block_inserts=args.resolve_inserts,
    )
    non_empty = [m for m in meshes if m.faces]
    if not non_empty:
        print(f"Error: no tessellated geometry produced from {in_path}", file=sys.stderr)
        return 1

    combined = merge_meshes(non_empty, name=in_path.stem)
    if fmt == "glb":
        written = export_glb(combined, out_path)
    elif fmt == "obj":
        written = export_obj(combined, out_path)
    else:
        written = export_stl(combined, out_path)

    print(
        f"Exported {len(non_empty)} entity mesh(es) ({combined.diagnostics.vertex_count} vertices, "
        f"{combined.diagnostics.face_count} faces) to {written}"
    )
    return 0


def _cmd_verify(args: argparse.Namespace) -> int:
    path = Path(args.file)
    if not path.is_file():
        print(f"Error: file not found: {path}", file=sys.stderr)
        return 2

    loaded = load_acis_models(path, include_blocks=True, resolve_inserts=True)
    if not loaded:
        result = {"file": str(path), "passed": False, "reason": "No ACIS entities found", "entities": []}
        if args.json:
            print(json.dumps(result, indent=2))
        else:
            print(f"FAIL: {path} (0 ACIS entities found)")
        return 1

    all_passed = True
    ent_reports: list[dict[str, Any]] = []
    for lm in loaded:
        mesh = tessellate_acis_model(
            lm.model,
            name=lm.name,
            angular_segments=32,
            entity_type=lm.entity_type,
            section=lm.section,
            handle=lm.handle,
        )
        d = mesh.diagnostics
        if d.is_open_sheet:
            ok = d.face_count > 0 and d.non_manifold_edges == 0 and len(mesh.warnings) == 0
        else:
            ok = (
                d.is_watertight_manifold
                and d.boundary_edges == 0
                and d.non_manifold_edges == 0
                and d.signed_volume_mm3 > 0.0
                and len(mesh.warnings) == 0
            )
        if not ok:
            all_passed = False
        ent_reports.append(
            {
                "name": mesh.name,
                "entity_type": mesh.entity_type,
                "source_format": mesh.source_format,
                "passed": ok,
                "face_count": d.face_count,
                "boundary_edges": d.boundary_edges,
                "non_manifold_edges": d.non_manifold_edges,
                "euler_chi": d.euler_chi,
                "is_watertight_manifold": d.is_watertight_manifold,
                "is_open_sheet": d.is_open_sheet,
                "signed_volume_mm3": round(d.signed_volume_mm3, 6),
                "warnings": mesh.warnings,
            }
        )

    report = {
        "file": str(path),
        "passed": all_passed,
        "entity_count": len(ent_reports),
        "entities": ent_reports,
    }
    if args.json:
        print(json.dumps(report, indent=2))
    else:
        tag = "PASS" if all_passed else "FAIL"
        print(f"{tag}: {path} ({len(ent_reports)} entities)")
        for r in ent_reports:
            et = "PASS" if r["passed"] else "FAIL"
            print(
                f"  [{et}] {r['name']} ({r['entity_type']}): F={r['face_count']} "
                f"bnd={r['boundary_edges']} nm={r['non_manifold_edges']} vol={r['signed_volume_mm3']:.3f}"
            )
    return 0 if all_passed else 1


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="dxf-acis",
        description="Clean-room DXF/SAT/SAB ACIS inspection, mesh/STEP conversion, and manifold verification.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_ins = sub.add_parser("inspect", help="Inspect ACIS entities inside a DXF, SAT, or SAB file.")
    p_ins.add_argument("file", help="Path to input .dxf, .sat, or .sab file")
    p_ins.add_argument("--json", action="store_true", help="Output JSON report")
    p_ins.add_argument(
        "--include-blocks",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Include ACIS entities defined in DXF BLOCKS section",
    )
    p_ins.add_argument(
        "--resolve-inserts",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Resolve DXF INSERT placements referencing blocks",
    )
    p_ins.set_defaults(func=_cmd_inspect)

    p_conv = sub.add_parser("convert", help="Convert DXF/SAT/SAB ACIS geometry to GLB, OBJ, STL, or STEP.")
    p_conv.add_argument("file", help="Path to input .dxf, .sat, or .sab file")
    p_conv.add_argument("-o", "--out", required=True, help="Output file path")
    p_conv.add_argument(
        "--format",
        choices=("glb", "obj", "stl", "step"),
        default=None,
        help="Output format (inferred from output filename suffix if omitted)",
    )
    p_conv.add_argument("--segments", type=int, default=32, help="Angular curve segments (default: 32)")
    p_conv.add_argument(
        "--include-blocks",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Include ACIS entities defined in DXF BLOCKS section",
    )
    p_conv.add_argument(
        "--resolve-inserts",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Resolve DXF INSERT placements referencing blocks",
    )
    p_conv.set_defaults(func=_cmd_convert)

    p_ver = sub.add_parser("verify", help="Verify watertight manifold and geometric integrity of all ACIS entities.")
    p_ver.add_argument("file", help="Path to input .dxf, .sat, or .sab file")
    p_ver.add_argument("--json", action="store_true", help="Output JSON report")
    p_ver.set_defaults(func=_cmd_verify)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
