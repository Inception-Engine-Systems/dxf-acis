# SPDX-License-Identifier: LGPL-2.1-or-later
"""
Clean-room DXF 3DSOLID / REGION / BODY / SURFACE (ACIS .sat & .sab) to watertight 3D mesh library.

Zero external dependencies (Python 3 stdlib only). Supports:
- Legacy AutoCAD R2000-R2012 obfuscated SAT in DXF group codes 3 / 1 (including AutoCAD '^ ' escaping)
- Modern AutoCAD R2013-R2024 binary SAB ('ACIS BinaryFile' & 'ASM BinaryFile4') in SECTION ACDSDATA & inline group 310
- Standalone Spatial ACIS .sat files (v400 through v2800 / Autodesk ASM v20800-v23100+)
- ENTITIES and BLOCKS section discovery
- Shared-edge watertight manifold tessellation for analytic surfaces:
  plane-surface (multi-hole bridging + ear clipping), cone-surface (cylinders, elliptical cylinders,
  pointed cones with degenerate apex loops, truncated cones, trimmed cylindrical arc patches),
  sphere-surface, and torus-surface (full closed tori + two-ring trimmed toroidal elbows/fillets).
- Explicit open-sheet handling for REGION and EXTRUDEDSURFACE entities.
- Clean-room LGPL-2.1-or-later FreeCAD Draft/Import integration hooks (Mesh::Feature & Part::Feature bridge).
"""

from __future__ import annotations

import itertools
import json
import math
import re
import struct
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from .nurbs import (
    SurfaceUVProjector,
    _detect_linear_v_extrusion,
    build_acis_subtype_table,
    eval_bspline_curve,
    eval_bspline_pcurve,
    eval_bspline_surface,
    eval_bspline_surface_normal,
    parse_acis_bspline_curve,
    parse_acis_bspline_surface,
    parse_acis_pcurve,
    refine_uv_triangulation,
)

Vec3 = tuple[float, float, float]
Vec2 = tuple[float, float]


# ---------------------------------------------------------------------------
# Vector & Transform Helpers
# ---------------------------------------------------------------------------


def _v_add(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a: Vec3, b: Vec3) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a: Vec3, s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a: Vec3, b: Vec3) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_len(a: Vec3) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _v_norm(a: Vec3) -> Vec3:
    ln = _v_len(a)
    if ln <= 1e-15:
        return (0.0, 0.0, 1.0)
    return (a[0] / ln, a[1] / ln, a[2] / ln)


def _plane_basis(normal: Vec3) -> tuple[Vec3, Vec3, Vec3]:
    n = _v_norm(normal)
    ref = (1.0, 0.0, 0.0) if abs(n[0]) < 0.85 else (0.0, 1.0, 0.0)
    u = _v_norm(_v_cross(ref, n))
    v = _v_norm(_v_cross(n, u))
    return u, v, n


def _tri_normal(p0: Vec3, p1: Vec3, p2: Vec3) -> Vec3:
    return _v_cross(_v_sub(p1, p0), _v_sub(p2, p0))


def _wrap_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


# ---------------------------------------------------------------------------
# DXF ACIS Payload Extraction (R2000-R2012 Obfuscated .sat & R2013+ ACDSDATA .sab)
# ---------------------------------------------------------------------------

ACIS_DXF_ENTITY_TYPES = frozenset(
    {
        "3DSOLID",
        "REGION",
        "BODY",
        "SURFACE",
        "EXTRUDEDSURFACE",
        "REVOLVEDSURFACE",
        "SWEPTSURFACE",
        "LOFTEDSURFACE",
        "PLANESURFACE",
    }
)


def decode_dxf_acis_sat_lines(lines: list[str]) -> str:
    """Decode AutoCAD DXF group 1 / 3 obfuscated ACIS SAT lines into plain SAT text.

    Handles AutoCAD/ODA '^ ' (0x5E 0x20) escaping for ASCII 'A' (159 - 65 = 94 = '^').
    """
    out_lines: list[str] = []
    for line in lines:
        s = line.rstrip("\r\n")
        chars: list[str] = []
        i = 0
        n = len(s)
        while i < n:
            ch = s[i]
            if ch == "^" and i + 1 < n and s[i + 1] == " ":
                chars.append("A")
                i += 2
                continue
            code = ord(ch)
            if 33 <= code <= 126:
                chars.append(chr(159 - code))
            else:
                chars.append(ch)
            i += 1
        out_lines.append("".join(chars))
    return "\n".join(out_lines)


def encode_dxf_acis_sat_lines(sat_text: str, chunk_size: int = 240) -> list[tuple[int, str]]:
    """Encode plain ACIS SAT text into AutoCAD-compatible DXF group (3, 1) obfuscated pairs."""
    pairs: list[tuple[int, str]] = []
    for raw_line in sat_text.splitlines():
        enc_chars: list[str] = []
        for ch in raw_line:
            if ch == "A":
                enc_chars.append("^ ")
                continue
            code = ord(ch)
            if 33 <= code <= 126:
                enc_chars.append(chr(159 - code))
            else:
                enc_chars.append(ch)
        enc_line = "".join(enc_chars)
        if len(enc_line) <= chunk_size:
            pairs.append((1, enc_line))
        else:
            idx = 0
            while idx < len(enc_line) - chunk_size:
                pairs.append((3, enc_line[idx : idx + chunk_size]))
                idx += chunk_size
            pairs.append((1, enc_line[idx:]))
    return pairs


@dataclass
class ExtractedDxfAcisEntity:
    entity_type: str
    handle: str
    layer: str
    color: int
    format_kind: str  # "sat" or "sab"
    section: str = "ENTITIES"
    block_name: str = ""
    sat_text: str = ""
    sab_bytes: bytes = b""


def _split_dxf_lines(text: str) -> list[str]:
    """Split DXF text into lines at CR/LF only.

    str.splitlines() also breaks at U+0085, U+2028, U+2029, VT, FF and the C0 separators. Any of those inside a text
    value would shift every group pair after it by one line.
    """
    return text.replace("\r\n", "\n").replace("\r", "\n").split("\n")


def extract_dxf_3dsolids(
    dxf_source: str | Path | bytes,
    include_blocks: bool = True,
) -> list[ExtractedDxfAcisEntity]:
    """Extract 3DSOLID, REGION, BODY, and ACIS SURFACE payloads from DXF, SAT, or SAB inputs.

    Supports legacy inline SAT (group 3 / 1), inline SAB (group 310), R2013+
    SECTION ACDSDATA ASM_Data binary blobs linked via handle (group 5 <-> group 320),
    and standalone Spatial ACIS / ASM .sat and .sab files or payloads.
    """
    if isinstance(dxf_source, bytes):
        if dxf_source.startswith(SAB_MAGIC_PREFIXES):
            return [
                ExtractedDxfAcisEntity(
                    entity_type="3DSOLID",
                    handle="1",
                    layer="0",
                    color=256,
                    format_kind="sab",
                    section="ENTITIES",
                    block_name="",
                    sab_bytes=dxf_source,
                )
            ]
        text = dxf_source.decode("utf-8", errors="ignore")
    elif isinstance(dxf_source, Path):
        raw = dxf_source.read_bytes()
        if dxf_source.suffix.lower() == ".sab" or raw.startswith(SAB_MAGIC_PREFIXES):
            return [
                ExtractedDxfAcisEntity(
                    entity_type="3DSOLID",
                    handle="1",
                    layer="0",
                    color=256,
                    format_kind="sab",
                    section="ENTITIES",
                    block_name="",
                    sab_bytes=raw,
                )
            ]
        text = raw.decode("utf-8", errors="ignore")
        if dxf_source.suffix.lower() == ".sat" or (
            "SECTION" not in text and ("End-of-ACIS-data" in text or "End-of-ASM-data" in text)
        ):
            return [
                ExtractedDxfAcisEntity(
                    entity_type="3DSOLID",
                    handle="1",
                    layer="0",
                    color=256,
                    format_kind="sat",
                    section="ENTITIES",
                    block_name="",
                    sat_text=text,
                )
            ]
    else:
        p = Path(dxf_source)
        if "\n" not in dxf_source and p.exists() and p.is_file():
            return extract_dxf_3dsolids(p, include_blocks=include_blocks)
        text = dxf_source
        if "SECTION" not in text and ("End-of-ACIS-data" in text or "End-of-ASM-data" in text):
            return [
                ExtractedDxfAcisEntity(
                    entity_type="3DSOLID",
                    handle="1",
                    layer="0",
                    color=256,
                    format_kind="sat",
                    section="ENTITIES",
                    block_name="",
                    sat_text=text,
                )
            ]

    raw_lines = _split_dxf_lines(text)
    pairs: list[tuple[int, str]] = []
    for i in range(0, len(raw_lines) - 1, 2):
        try:
            code = int(raw_lines[i].strip())
        except ValueError:
            continue
        pairs.append((code, raw_lines[i + 1].rstrip("\r\n")))

    # Pass 1: collect ACDSDATA ASM_Data binary blobs keyed by uppercase entity handle
    acds_blobs: dict[str, bytes] = {}
    cur_sec: str | None = None
    expect_sec = False
    in_acds_rec = False
    acds_handle = ""
    acds_prop = ""
    acds_hex: list[str] = []

    def _flush_acds() -> None:
        nonlocal acds_handle, acds_prop, acds_hex
        if in_acds_rec and acds_handle and acds_hex:
            raw_hex = "".join(acds_hex).replace(" ", "").strip()
            if raw_hex:
                try:
                    acds_blobs[acds_handle.upper()] = bytes.fromhex(raw_hex)
                except ValueError:
                    pass
        acds_handle = ""
        acds_prop = ""
        acds_hex = []

    for code, val in pairs:
        sval = val.strip()
        if code == 0 and sval == "SECTION":
            expect_sec = True
            continue
        if expect_sec and code == 2:
            expect_sec = False
            cur_sec = sval
            continue
        expect_sec = False

        if cur_sec != "ACDSDATA":
            continue
        if code == 0:
            _flush_acds()
            if sval == "ENDSEC":
                in_acds_rec = False
                cur_sec = None
            else:
                in_acds_rec = sval == "ACDSRECORD"
            continue
        if not in_acds_rec:
            continue
        if code == 320 and not acds_handle:
            acds_handle = sval
        elif code == 2:
            acds_prop = sval
        elif code == 310 and acds_prop == "ASM_Data":
            acds_hex.append(sval)
    _flush_acds()

    # Pass 2: collect ACIS entities in ENTITIES (and optionally BLOCKS)
    allowed_sections = {"ENTITIES", "BLOCKS"} if include_blocks else {"ENTITIES"}
    entities: list[ExtractedDxfAcisEntity] = []
    cur_sec = None
    expect_sec = False
    cur_block = ""
    in_block_header = False

    cur_type: str | None = None
    cur_handle = ""
    cur_layer = "0"
    cur_color = 256
    sat_parts: list[str] = []
    sat_buf = ""
    sab_hex_chunks: list[str] = []

    def _flush_entity() -> None:
        nonlocal cur_type, cur_handle, cur_layer, cur_color, sat_parts, sat_buf, sab_hex_chunks
        if cur_type in ACIS_DXF_ENTITY_TYPES and cur_sec in allowed_sections:
            if sat_buf:
                sat_parts.append(sat_buf)
                sat_buf = ""
            inline_sab: bytes | None = None
            if sab_hex_chunks:
                raw_hex = "".join(sab_hex_chunks).replace(" ", "").strip()
                if raw_hex:
                    try:
                        cand = bytes.fromhex(raw_hex)
                        if cand.startswith(SAB_MAGIC_PREFIXES):
                            inline_sab = cand
                    except ValueError:
                        pass
            if inline_sab is not None:
                entities.append(
                    ExtractedDxfAcisEntity(
                        entity_type=cur_type,
                        handle=cur_handle,
                        layer=cur_layer,
                        color=cur_color,
                        format_kind="sab",
                        section=cur_sec,
                        block_name=cur_block if cur_sec == "BLOCKS" else "",
                        sab_bytes=inline_sab,
                    )
                )
            elif sat_parts:
                joined = "\n".join(sat_parts)
                if (
                    "End-of-ACIS-data" in joined
                    or "End-of-ASM-data" in joined
                    or "plane-surface" in joined
                    or "torus-surface" in joined
                    or "cone-surface" in joined
                    or "sphere-surface" in joined
                    or "body " in joined
                ):
                    sat_text = joined
                else:
                    sat_text = decode_dxf_acis_sat_lines(sat_parts)
                entities.append(
                    ExtractedDxfAcisEntity(
                        entity_type=cur_type,
                        handle=cur_handle,
                        layer=cur_layer,
                        color=cur_color,
                        format_kind="sat",
                        section=cur_sec,
                        block_name=cur_block if cur_sec == "BLOCKS" else "",
                        sat_text=sat_text,
                    )
                )
            elif cur_handle and cur_handle.upper() in acds_blobs:
                entities.append(
                    ExtractedDxfAcisEntity(
                        entity_type=cur_type,
                        handle=cur_handle,
                        layer=cur_layer,
                        color=cur_color,
                        format_kind="sab",
                        section=cur_sec,
                        block_name=cur_block if cur_sec == "BLOCKS" else "",
                        sab_bytes=acds_blobs[cur_handle.upper()],
                    )
                )

        cur_type = None
        cur_handle = ""
        cur_layer = "0"
        cur_color = 256
        sat_parts = []
        sat_buf = ""
        sab_hex_chunks = []

    for code, val in pairs:
        sval = val.strip()
        if code == 0 and sval == "SECTION":
            _flush_entity()
            expect_sec = True
            continue
        if expect_sec and code == 2:
            expect_sec = False
            cur_sec = sval
            cur_block = ""
            in_block_header = False
            continue
        expect_sec = False

        if cur_sec not in allowed_sections:
            continue

        if code == 0:
            _flush_entity()
            in_block_header = False
            if sval == "ENDSEC":
                cur_sec = None
                cur_block = ""
            elif sval == "BLOCK":
                in_block_header = True
                cur_block = ""
            elif sval == "ENDBLK":
                cur_block = ""
            elif sval in ACIS_DXF_ENTITY_TYPES:
                cur_type = sval
            continue

        if in_block_header:
            if code == 2 and not cur_block:
                cur_block = sval
            continue

        if cur_type is None:
            continue

        if code == 5 and not cur_handle:
            cur_handle = sval
        elif code == 8:
            cur_layer = sval
        elif code == 62:
            try:
                cur_color = int(sval)
            except ValueError:
                pass
        elif code == 3:
            sat_buf += val
        elif code == 1:
            sat_buf += val
            sat_parts.append(sat_buf)
            sat_buf = ""
        elif code == 310:
            sab_hex_chunks.append(sval)

    _flush_entity()
    return entities


# ---------------------------------------------------------------------------
# ACIS SAT & SAB Record Representation and Parsers
# ---------------------------------------------------------------------------


@dataclass
class AcisHeader:
    version: int = 700
    num_records: int = 0
    num_entities: int = 0
    has_history: int = 0
    product_id: str = ""
    acis_version: str = ""
    date_str: str = ""
    units_scale_mm: float = 1.0
    resabs: float = 1e-6
    resnor: float = 1e-10


@dataclass
class AcisRecord:
    index: int
    entity_type: str
    tokens: list[Any]  # ints, floats, strs, bools, ("ref", int), ("pos", Vec3), ("vec", Vec3), ...


@dataclass
class AcisModel:
    header: AcisHeader
    records: dict[int, AcisRecord] = field(default_factory=dict)
    source_format: str = "sat"


def _tokenize_sat_record(rec_text: str) -> list[Any]:
    tokens: list[Any] = []
    i = 0
    n = len(rec_text)
    while i < n:
        ch = rec_text[i]
        if ch.isspace():
            i += 1
            continue
        if ch == "@":
            j = i + 1
            while j < n and rec_text[j].isdigit():
                j += 1
            if j > i + 1 and j < n and rec_text[j] == " ":
                slen = int(rec_text[i + 1 : j])
                start = j + 1
                tokens.append(rec_text[start : start + slen])
                i = start + slen
                continue
        if ch in ("{", "}"):
            tokens.append(ch)
            i += 1
            continue
        j = i
        while j < n and not rec_text[j].isspace() and rec_text[j] not in ("{", "}"):
            j += 1
        word = rec_text[i:j]
        i = j
        if word.startswith("$"):
            try:
                tokens.append(("ref", int(word[1:])))
                continue
            except ValueError:
                pass
        if re.fullmatch(r"[+-]?\d+", word):
            tokens.append(int(word))
            continue
        if re.fullmatch(r"[+-]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][+-]?\d+)?", word):
            tokens.append(float(word))
            continue
        tokens.append(word)
    return tokens


def _parse_sat_header_strings(line: str) -> list[str]:
    """Parse SAT header line 2 which uses either '@len str' (v700+) or 'len str' (v400/v2800/ASM)."""
    s = line.strip()
    if "@" in s:
        toks = _tokenize_sat_record(s)
        return [str(t) for t in toks if isinstance(t, str)]
    out: list[str] = []
    i = 0
    n = len(s)
    while i < n and len(out) < 3:
        while i < n and s[i].isspace():
            i += 1
        j = i
        while j < n and s[j].isdigit():
            j += 1
        if j == i:
            break
        slen = int(s[i:j])
        if j < n and s[j] == " ":
            start = j + 1
            out.append(s[start : start + slen])
            i = start + slen
        else:
            break
    return out


def parse_acis_sat(sat_text: str) -> AcisModel:
    """Parse ACIS ASCII SAT text (v400 through v2800 / ASM v20800-v23100+) into an AcisModel."""
    lines = [ln.rstrip("\r\n") for ln in sat_text.splitlines() if ln.strip()]
    if len(lines) < 3:
        raise ValueError("SAT stream has fewer than 3 header lines")

    h1 = lines[0].split()
    header = AcisHeader(
        version=int(h1[0]) if len(h1) > 0 and h1[0].isdigit() else 700,
        num_records=int(h1[1]) if len(h1) > 1 and h1[1].lstrip("-").isdigit() else 0,
        num_entities=int(h1[2]) if len(h1) > 2 and h1[2].lstrip("-").isdigit() else 0,
        has_history=int(h1[3]) if len(h1) > 3 and h1[3].isdigit() else 0,
    )
    str_toks = _parse_sat_header_strings(lines[1])
    if len(str_toks) >= 1:
        header.product_id = str_toks[0]
    if len(str_toks) >= 2:
        header.acis_version = str_toks[1]
    if len(str_toks) >= 3:
        header.date_str = str_toks[2]

    h3 = lines[2].split()
    if len(h3) >= 1:
        try:
            header.units_scale_mm = float(h3[0])
        except ValueError:
            pass
    if len(h3) >= 2:
        try:
            header.resabs = float(h3[1])
        except ValueError:
            pass
    if len(h3) >= 3:
        try:
            header.resnor = float(h3[2])
        except ValueError:
            pass

    body_lines = lines[3:]
    # Spatial ACIS v2800+ optional checksum/file-id line ('T @52 ...' or 'F') with no '#' terminator
    if body_lines and "#" not in body_lines[0]:
        first_stripped = body_lines[0].strip()
        if first_stripped in ("T", "F") or first_stripped.startswith(("T ", "F ")):
            body_lines = body_lines[1:]

    body_text = "\n".join(body_lines)
    for end_marker in ("End-of-ACIS-data", "End-of-ASM-data"):
        if end_marker in body_text:
            body_text = body_text.split(end_marker, 1)[0]

    records: dict[int, AcisRecord] = {}
    implicit_idx = 0
    for chunk in body_text.split("#"):
        rec_str = chunk.strip()
        if not rec_str:
            continue
        toks = _tokenize_sat_record(rec_str)
        if not toks:
            continue
        rec_idx = implicit_idx
        if isinstance(toks[0], int) and toks[0] <= 0 and len(toks) > 1 and isinstance(toks[1], str):
            rec_idx = -toks[0]
            toks = toks[1:]
        elif isinstance(toks[0], str) and re.fullmatch(r"-\d+", toks[0]) and len(toks) > 1:
            rec_idx = int(toks[0][1:])
            toks = toks[1:]
        entity_type = str(toks[0]).lower()
        records[rec_idx] = AcisRecord(index=rec_idx, entity_type=entity_type, tokens=toks[1:])
        implicit_idx = max(implicit_idx + 1, rec_idx + 1)

    return AcisModel(header=header, records=records, source_format="sat")


# Standard ACIS BinaryFile / ASM BinaryFile4 token tags (0x02..0x17)
SAB_MAGIC_PREFIXES = (b"ACIS BinaryFile", b"ASM BinaryFile4", b"ASM BinaryFile")
SAB_TAG_CHAR = 0x02
SAB_TAG_SHORT = 0x03
SAB_TAG_INT = 0x04
SAB_TAG_FLOAT32 = 0x05
SAB_TAG_DOUBLE = 0x06
SAB_TAG_STR_1 = 0x07
SAB_TAG_STR_2 = 0x08
SAB_TAG_STR_4 = 0x09
SAB_TAG_TRUE = 0x0A
SAB_TAG_FALSE = 0x0B
SAB_TAG_REF = 0x0C
SAB_TAG_IDENT = 0x0D
SAB_TAG_SUBIDENT = 0x0E
SAB_TAG_SUBTYPE_OPEN = 0x0F
SAB_TAG_SUBTYPE_CLOSE = 0x10
SAB_TAG_TERM = 0x11
SAB_TAG_VERBATIM = 0x12
SAB_TAG_POSITION = 0x13
SAB_TAG_VECTOR = 0x14
SAB_TAG_ENUM = 0x15
SAB_TAG_VEC2 = 0x16
SAB_TAG_INT64 = 0x17


def _pack_sab_str(buf: bytearray, s: str) -> None:
    sb = s.encode("utf-8")
    if len(sb) < 256:
        buf.append(SAB_TAG_STR_1)
        buf.append(len(sb))
    elif len(sb) < 65536:
        buf.append(SAB_TAG_STR_2)
        buf.extend(struct.pack("<H", len(sb)))
    else:
        buf.append(SAB_TAG_STR_4)
        buf.extend(struct.pack("<I", len(sb)))
    buf.extend(sb)


def serialize_acis_sab(header: AcisHeader, records: dict[int, AcisRecord]) -> bytes:
    """Serialize an ACIS model into standard ACIS BinaryFile (.sab) byte format."""
    buf = bytearray()
    buf.extend(b"ACIS BinaryFile")  # Exact 15-byte magic, no null terminator
    buf.extend(
        struct.pack(
            "<IIII",
            header.version,
            len(records),
            header.num_entities or len(records),
            header.has_history,
        )
    )
    for s in (
        header.product_id or "ACIS_CleanRoom",
        header.acis_version or "ACIS 24.0 NT",
        header.date_str or "Sat Nov 21 12:30:00 2026",
    ):
        _pack_sab_str(buf, s)

    for dval in (header.units_scale_mm, header.resabs, header.resnor):
        buf.append(SAB_TAG_DOUBLE)
        buf.extend(struct.pack("<d", float(dval)))

    for idx in sorted(records.keys()):
        rec = records[idx]
        parts = rec.entity_type.split("-")
        for sub in parts[:-1]:
            sb = sub.encode("utf-8")
            buf.append(SAB_TAG_SUBIDENT)
            buf.append(len(sb))
            buf.extend(sb)
        eb = parts[-1].encode("utf-8")
        buf.append(SAB_TAG_IDENT)
        buf.append(len(eb))
        buf.extend(eb)

        for tok in rec.tokens:
            if isinstance(tok, tuple) and len(tok) == 2:
                kind, val = tok
                if kind == "ref":
                    buf.append(SAB_TAG_REF)
                    buf.extend(struct.pack("<i", int(val)))
                elif kind == "pos":
                    buf.append(SAB_TAG_POSITION)
                    buf.extend(struct.pack("<ddd", float(val[0]), float(val[1]), float(val[2])))
                elif kind == "vec":
                    buf.append(SAB_TAG_VECTOR)
                    buf.extend(struct.pack("<ddd", float(val[0]), float(val[1]), float(val[2])))
                elif kind == "enum":
                    buf.append(SAB_TAG_ENUM)
                    buf.extend(struct.pack("<i", int(val)))
            elif isinstance(tok, bool):
                buf.append(SAB_TAG_TRUE if tok else SAB_TAG_FALSE)
            elif isinstance(tok, int):
                buf.append(SAB_TAG_INT)
                buf.extend(struct.pack("<i", tok))
            elif isinstance(tok, float):
                buf.append(SAB_TAG_DOUBLE)
                buf.extend(struct.pack("<d", tok))
            elif isinstance(tok, str):
                _pack_sab_str(buf, tok)
        buf.append(SAB_TAG_TERM)

    for sub in ("End", "of", "ACIS"):
        sb = sub.encode("utf-8")
        buf.append(SAB_TAG_SUBIDENT)
        buf.append(len(sb))
        buf.extend(sb)
    end_b = b"data"
    buf.append(SAB_TAG_IDENT)
    buf.append(len(end_b))
    buf.extend(end_b)
    return bytes(buf)


def parse_acis_sab(sab_bytes: bytes) -> AcisModel:
    """Parse real AutoCAD / Spatial ACIS BinaryFile & ASM BinaryFile4 (.sab) payloads."""
    if sab_bytes.startswith(b"ACIS BinaryFile\x00"):
        pos = 16
    elif sab_bytes.startswith((b"ACIS BinaryFile", b"ASM BinaryFile4", b"ASM BinaryFile\x00")):
        pos = 15
    elif sab_bytes.startswith(b"ASM BinaryFile"):
        pos = 14
    else:
        raise ValueError("Invalid SAB magic header")

    version, num_records, num_entities, has_history = struct.unpack_from("<IIII", sab_bytes, pos)
    pos += 16
    header = AcisHeader(
        version=int(version),
        num_records=int(num_records),
        num_entities=int(num_entities),
        has_history=int(has_history),
    )

    header_strs: list[str] = []
    for _ in range(3):
        if pos >= len(sab_bytes):
            break
        tag = sab_bytes[pos]
        if tag == SAB_TAG_STR_1:
            pos += 1
            ln = sab_bytes[pos]
            pos += 1
            header_strs.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        elif tag == SAB_TAG_STR_2:
            pos += 1
            (ln,) = struct.unpack_from("<H", sab_bytes, pos)
            pos += 2
            header_strs.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        elif tag == SAB_TAG_STR_4:
            pos += 1
            (ln,) = struct.unpack_from("<I", sab_bytes, pos)
            pos += 4
            header_strs.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        else:
            break
    if len(header_strs) >= 1:
        header.product_id = header_strs[0]
    if len(header_strs) >= 2:
        header.acis_version = header_strs[1]
    if len(header_strs) >= 3:
        header.date_str = header_strs[2]

    # Header doubles are tagged with 0x06 in real AutoCAD/Spatial SAB (or raw <ddd in legacy streams)
    if pos < len(sab_bytes) and sab_bytes[pos] == SAB_TAG_DOUBLE:
        hdr_doubles: list[float] = []
        for _ in range(3):
            if pos < len(sab_bytes) and sab_bytes[pos] == SAB_TAG_DOUBLE:
                pos += 1
                (dval,) = struct.unpack_from("<d", sab_bytes, pos)
                pos += 8
                hdr_doubles.append(float(dval))
        if len(hdr_doubles) >= 1:
            header.units_scale_mm = hdr_doubles[0]
        if len(hdr_doubles) >= 2:
            header.resabs = hdr_doubles[1]
        if len(hdr_doubles) >= 3:
            header.resnor = hdr_doubles[2]
    elif pos + 24 <= len(sab_bytes):
        header.units_scale_mm, header.resabs, header.resnor = struct.unpack_from("<ddd", sab_bytes, pos)
        pos += 24

    records: dict[int, AcisRecord] = {}
    rec_idx = 0
    name_parts: list[str] = []
    cur_tokens: list[Any] = []
    subtype_depth = 0
    n = len(sab_bytes)

    while pos < n:
        tag = sab_bytes[pos]
        pos += 1
        if tag == SAB_TAG_SUBIDENT:
            ln = sab_bytes[pos]
            pos += 1
            s = sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore")
            pos += ln
            if subtype_depth == 0 and not cur_tokens:
                name_parts.append(s)
            else:
                cur_tokens.append(("subid", s))
        elif tag == SAB_TAG_IDENT:
            ln = sab_bytes[pos]
            pos += 1
            s = sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore")
            pos += ln
            if subtype_depth == 0 and not cur_tokens:
                name_parts.append(s)
                joined_name = "-".join(name_parts)
                if joined_name.startswith(("End-of-ACIS", "End-of-ASM")):
                    break
            else:
                cur_tokens.append(("id", s))
        elif tag == SAB_TAG_TERM:
            if name_parts:
                etype = "-".join(name_parts).lower()
                records[rec_idx] = AcisRecord(index=rec_idx, entity_type=etype, tokens=cur_tokens)
                rec_idx += 1
            name_parts = []
            cur_tokens = []
            subtype_depth = 0
        elif tag == SAB_TAG_CHAR:
            cur_tokens.append(int(sab_bytes[pos]))
            pos += 1
        elif tag == SAB_TAG_SHORT:
            (val,) = struct.unpack_from("<h", sab_bytes, pos)
            pos += 2
            cur_tokens.append(int(val))
        elif tag == SAB_TAG_INT:
            (val,) = struct.unpack_from("<i", sab_bytes, pos)
            pos += 4
            cur_tokens.append(int(val))
        elif tag == SAB_TAG_FLOAT32:
            (val,) = struct.unpack_from("<f", sab_bytes, pos)
            pos += 4
            cur_tokens.append(float(val))
        elif tag == SAB_TAG_DOUBLE:
            (val,) = struct.unpack_from("<d", sab_bytes, pos)
            pos += 8
            cur_tokens.append(float(val))
        elif tag == SAB_TAG_STR_1:
            ln = sab_bytes[pos]
            pos += 1
            cur_tokens.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        elif tag == SAB_TAG_STR_2:
            (ln,) = struct.unpack_from("<H", sab_bytes, pos)
            pos += 2
            cur_tokens.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        elif tag == SAB_TAG_STR_4:
            (ln,) = struct.unpack_from("<I", sab_bytes, pos)
            pos += 4
            cur_tokens.append(sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore"))
            pos += ln
        elif tag == SAB_TAG_TRUE:
            cur_tokens.append(True)
        elif tag == SAB_TAG_FALSE:
            cur_tokens.append(False)
        elif tag == SAB_TAG_REF:
            (ref_id,) = struct.unpack_from("<i", sab_bytes, pos)
            pos += 4
            cur_tokens.append(("ref", int(ref_id)))
        elif tag == SAB_TAG_SUBTYPE_OPEN:
            subtype_depth += 1
            cur_tokens.append("{")
        elif tag == SAB_TAG_SUBTYPE_CLOSE:
            subtype_depth = max(0, subtype_depth - 1)
            cur_tokens.append("}")
        elif tag == SAB_TAG_VERBATIM:
            (ln,) = struct.unpack_from("<I", sab_bytes, pos)
            pos += 4
            cur_tokens.append(("verbatim", sab_bytes[pos : pos + ln].decode("utf-8", errors="ignore")))
            pos += ln
        elif tag == SAB_TAG_POSITION:
            xyz = struct.unpack_from("<ddd", sab_bytes, pos)
            pos += 24
            cur_tokens.append(("pos", (float(xyz[0]), float(xyz[1]), float(xyz[2]))))
        elif tag == SAB_TAG_VECTOR:
            xyz = struct.unpack_from("<ddd", sab_bytes, pos)
            pos += 24
            cur_tokens.append(("vec", (float(xyz[0]), float(xyz[1]), float(xyz[2]))))
        elif tag == SAB_TAG_ENUM:
            (val,) = struct.unpack_from("<i", sab_bytes, pos)
            pos += 4
            cur_tokens.append(("enum", int(val)))
        elif tag == SAB_TAG_VEC2:
            uv = struct.unpack_from("<dd", sab_bytes, pos)
            pos += 16
            cur_tokens.append(("vec2", (float(uv[0]), float(uv[1]))))
        elif tag == SAB_TAG_INT64:
            (val,) = struct.unpack_from("<q", sab_bytes, pos)
            pos += 8
            cur_tokens.append(int(val))
        else:
            raise ValueError(f"Unknown SAB token tag 0x{tag:02x} at byte offset {pos - 1}")

    return AcisModel(header=header, records=records, source_format="sab")


# ---------------------------------------------------------------------------
# Version-Agnostic ACIS Record Field Decoding (v400..v2800 / ASM v20800..v23100)
# ---------------------------------------------------------------------------


def _is_ref(tok: Any) -> bool:
    return isinstance(tok, tuple) and len(tok) == 2 and tok[0] == "ref"


def _strip_entity_header(rec: AcisRecord) -> list[Any]:
    """Strip ACIS base ENTITY header prefix across v400, v700+, v2800, and ASM v20800+ records.

    - v400:      [$attrib, <payload...>]
    - v700+/ASM: [$attrib, -1, $unk_ref, <payload...>]
    - v2800:     [$attrib, -1, -1, $unk_ref, <payload...>]
    - transform: [$attrib, (-1), <matrix/verbatim/vecs...>]
    """
    toks = rec.tokens
    if not toks:
        return []
    idx = 0
    # Base ENTITY attrib pointer ($attrib)
    if _is_ref(toks[idx]):
        idx += 1

    if rec.entity_type == "transform":
        # v700+ transform has one leading int (-1) after $attrib before 9-13 numbers / vecs / verbatim
        if idx < len(toks) and isinstance(toks[idx], int) and not isinstance(toks[idx], bool) and toks[idx] == -1:
            rem = toks[idx + 1 :]
            if rem and (
                (isinstance(rem[0], tuple) and rem[0][0] in ("vec", "pos", "verbatim"))
                or sum(1 for t in rem if isinstance(t, (int, float)) and not isinstance(t, bool)) >= 12
            ):
                idx += 1
        return toks[idx:]

    # Check for v700+ / v2800+ entity_id int(s) followed by $unk_ref
    j = idx
    int_count = 0
    while j < len(toks) and isinstance(toks[j], int) and not isinstance(toks[j], bool) and int_count < 2:
        j += 1
        int_count += 1
    if int_count > 0 and j < len(toks) and _is_ref(toks[j]):
        return toks[j + 1 :]

    return toks[idx:]


def _payload_refs(rec: AcisRecord) -> list[int]:
    return [t[1] for t in _strip_entity_header(rec) if _is_ref(t)]


def _payload_floats_and_vecs(rec: AcisRecord) -> list[float]:
    """Flatten payload floats/ints and SAB ('pos'/'vec') 3-tuples into a flat float stream."""
    out: list[float] = []
    for t in _strip_entity_header(rec):
        if isinstance(t, tuple) and len(t) == 2 and t[0] in ("pos", "vec"):
            out.extend((float(t[1][0]), float(t[1][1]), float(t[1][2])))
        elif isinstance(t, (int, float)) and not isinstance(t, bool):
            out.append(float(t))
    return out


def _payload_strs(rec: AcisRecord) -> list[str]:
    return [t for t in _strip_entity_header(rec) if isinstance(t, str)]


def _payload_bools(rec: AcisRecord) -> list[bool]:
    return [t for t in _strip_entity_header(rec) if isinstance(t, bool)]


def _is_coedge_type(etype: str) -> bool:
    return etype == "coedge" or etype.endswith("-coedge")


def _is_edge_type(etype: str) -> bool:
    return etype == "edge" or etype.endswith("-edge")


def _is_vertex_type(etype: str) -> bool:
    return etype == "vertex" or etype.endswith("-vertex")


def _find_ref_by_type(model: AcisModel, rec: AcisRecord, prefix: str) -> int | None:
    for r in _payload_refs(rec):
        if r >= 0 and r in model.records:
            et = model.records[r].entity_type
            if (
                et.startswith(prefix)
                or (prefix == "coedge" and _is_coedge_type(et))
                or (prefix == "edge" and _is_edge_type(et))
                or (prefix == "vertex" and _is_vertex_type(et))
            ):
                return r
    return None


def _sense_is_forward(rec: AcisRecord, default: bool = True) -> bool:
    """Decode ACIS orientation sense from SAT strings or SAB REVBIT booleans.

    In ACIS binary SAB files, REVBIT is False (0x0b) for FORWARD and True (0x0a) for REVERSED.
    """
    for s in _payload_strs(rec):
        sl = s.lower()
        if sl == "forward":
            return True
        if sl == "reversed":
            return False
    bools = _payload_bools(rec)
    if bools:
        return not bools[0]
    return default


def _face_is_double_sided(rec: AcisRecord) -> bool:
    for s in _payload_strs(rec):
        sl = s.lower()
        if sl == "double":
            return True
        if sl == "single":
            return False
    bools = _payload_bools(rec)
    if len(bools) >= 2:
        return bool(bools[1])
    return False


def _extract_transform(model: AcisModel, tref: int | None) -> tuple[tuple[Vec3, Vec3, Vec3], Vec3, float, bool]:
    ident = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    if tref is None or tref < 0 or tref not in model.records:
        return ident, (0.0, 0.0, 0.0), 1.0, False
    rec = model.records[tref]
    payload = _strip_entity_header(rec)

    # SAB 0x12 verbatim ASCII transform block (e.g. AutoCAD R2018 ezdxf_sphere.dxf)
    for t in payload:
        if isinstance(t, tuple) and len(t) == 2 and t[0] == "verbatim":
            vtoks = _tokenize_sat_record(str(t[1]))
            nums = [float(x) for x in vtoks if isinstance(x, (int, float)) and not isinstance(x, bool)]
            strs = [x.lower() for x in vtoks if isinstance(x, str)]
            if len(nums) >= 12:
                r0 = (nums[0], nums[1], nums[2])
                r1 = (nums[3], nums[4], nums[5])
                r2 = (nums[6], nums[7], nums[8])
                trans = (nums[9], nums[10], nums[11])
                scale = nums[12] if len(nums) >= 13 else 1.0
                det = _v_dot(r0, _v_cross(r1, r2)) * (scale**3)
                reflect = det < 0.0 or ("reflect" in strs and "no_reflect" not in strs)
                return (r0, r1, r2), trans, scale, reflect

    nums = _payload_floats_and_vecs(rec)
    if len(nums) < 12:
        return ident, (0.0, 0.0, 0.0), 1.0, False
    r0 = (nums[0], nums[1], nums[2])
    r1 = (nums[3], nums[4], nums[5])
    r2 = (nums[6], nums[7], nums[8])
    trans = (nums[9], nums[10], nums[11])
    scale = nums[12] if len(nums) >= 13 else 1.0
    det = _v_dot(r0, _v_cross(r1, r2)) * (scale**3)
    strs = [s.lower() for s in _payload_strs(rec)]
    bools = _payload_bools(rec)
    if strs:
        reflect = det < 0.0 or ("reflect" in strs and "no_reflect" not in strs)
    elif len(bools) >= 2:
        # SAB transform flags: (rotate_flag, reflect_flag, shear_flag)
        reflect = det < 0.0 or bool(bools[1])
    else:
        reflect = det < 0.0
    return (r0, r1, r2), trans, scale, reflect


def _apply_transform(p: Vec3, mat: tuple[Vec3, Vec3, Vec3], trans: Vec3, scale: float, units_mm: float) -> Vec3:
    r0, r1, r2 = mat
    x = (r0[0] * p[0] + r1[0] * p[1] + r2[0] * p[2]) * scale + trans[0]
    y = (r0[1] * p[0] + r1[1] * p[1] + r2[1] * p[2]) * scale + trans[1]
    z = (r0[2] * p[0] + r1[2] * p[1] + r2[2] * p[2]) * scale + trans[2]
    return (x * units_mm, y * units_mm, z * units_mm)


# ---------------------------------------------------------------------------
# 2D Polygon Hole Bridging & Ear Clipping (Zero T-Junctions)
# ---------------------------------------------------------------------------


def _signed_area_2d(pts: list[Vec2]) -> float:
    n = len(pts)
    area = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return 0.5 * area


def _cross_2d(a: Vec2, b: Vec2, c: Vec2) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _point_in_tri_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool:
    c1 = _cross_2d(a, b, p)
    c2 = _cross_2d(b, c, p)
    c3 = _cross_2d(c, a, p)
    eps = -1e-11
    return c1 >= eps and c2 >= eps and c3 >= eps


def _seg_blocks_bridge(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool:
    """Return True if open segment (c, d) intersects or touches open segment (a, b)."""
    if a == c or a == d or b == c or b == d:
        if (
            a != c
            and b != c
            and abs(_cross_2d(a, b, c)) <= 1e-10
            and min(a[0], b[0]) - 1e-10 <= c[0] <= max(a[0], b[0]) + 1e-10
            and min(a[1], b[1]) - 1e-10 <= c[1] <= max(a[1], b[1]) + 1e-10
        ):
            return True
        return (
            a != d
            and b != d
            and abs(_cross_2d(a, b, d)) <= 1e-10
            and min(a[0], b[0]) - 1e-10 <= d[0] <= max(a[0], b[0]) + 1e-10
            and min(a[1], b[1]) - 1e-10 <= d[1] <= max(a[1], b[1]) + 1e-10
        )
    d1 = _cross_2d(c, d, a)
    d2 = _cross_2d(c, d, b)
    d3 = _cross_2d(a, b, c)
    d4 = _cross_2d(a, b, d)
    if ((d1 > 1e-10 and d2 < -1e-10) or (d1 < -1e-10 and d2 > 1e-10)) and (
        (d3 > 1e-10 and d4 < -1e-10) or (d3 < -1e-10 and d4 > 1e-10)
    ):
        return True
    for pt in (c, d):
        if (
            abs(_cross_2d(a, b, pt)) <= 1e-10
            and min(a[0], b[0]) - 1e-10 <= pt[0] <= max(a[0], b[0]) + 1e-10
            and min(a[1], b[1]) - 1e-10 <= pt[1] <= max(a[1], b[1]) + 1e-10
        ):
            return True
    return False


def _in_ccw_wedge(p_prev: Vec2, p_curr: Vec2, p_next: Vec2, target: Vec2) -> bool:
    """Return True if ray p_curr->target falls strictly inside the CCW interior wedge at p_curr."""
    a_start = math.atan2(p_next[1] - p_curr[1], p_next[0] - p_curr[0]) % (2.0 * math.pi)
    a_end = math.atan2(p_prev[1] - p_curr[1], p_prev[0] - p_curr[0]) % (2.0 * math.pi)
    a_t = math.atan2(target[1] - p_curr[1], target[0] - p_curr[0]) % (2.0 * math.pi)
    span = (a_end - a_start) % (2.0 * math.pi)
    if span < 1e-11:
        span = 2.0 * math.pi
    rel = (a_t - a_start) % (2.0 * math.pi)
    return 1e-9 < rel < span - 1e-9


def _bridge_holes_2d(
    outer_vids: list[int],
    hole_loops: list[list[int]],
    uv_map: dict[int, Vec2],
) -> list[int]:
    """Bridge inner CW hole loops into an outer CCW polygon using shortest unobstructed bridges."""
    ring = list(outer_vids)
    if _signed_area_2d([uv_map[v] for v in ring]) < 0.0:
        ring.reverse()

    holes_cw: list[tuple[float, int, list[int]]] = []
    for h in hole_loops:
        h_clean = list(h)
        if _signed_area_2d([uv_map[v] for v in h_clean]) > 0.0:
            h_clean.reverse()
        max_idx = max(range(len(h_clean)), key=lambda idx: uv_map[h_clean[idx]][0])
        holes_cw.append((uv_map[h_clean[max_idx]][0], max_idx, h_clean))

    holes_cw.sort(key=lambda item: item[0], reverse=True)

    for h_pos, (_, max_idx, hole) in enumerate(holes_cw):
        n_ring = len(ring)
        n_hole = len(hole)
        other_hole_edges: list[tuple[Vec2, Vec2]] = []
        for oh_pos in range(h_pos + 1, len(holes_cw)):
            oh = holes_cw[oh_pos][2]
            for j in range(len(oh)):
                other_hole_edges.append((uv_map[oh[j]], uv_map[oh[(j + 1) % len(oh)]]))
        ring_edges = [(uv_map[ring[j]], uv_map[ring[(j + 1) % n_ring]]) for j in range(n_ring)]
        this_hole_edges = [(uv_map[hole[j]], uv_map[hole[(j + 1) % n_hole]]) for j in range(n_hole)]
        all_edges = ring_edges + this_hole_edges + other_hole_edges

        best_pair: tuple[float, int, int] | None = None
        candidate_m = [max_idx] + [idx for idx in range(n_hole) if idx != max_idx]
        for m_idx in candidate_m:
            m_vid = hole[m_idx]
            m_pt = uv_map[m_vid]
            h_prev = uv_map[hole[(m_idx - 1) % n_hole]]
            h_next = uv_map[hole[(m_idx + 1) % n_hole]]
            for p_idx in range(n_ring):
                p_vid = ring[p_idx]
                p_pt = uv_map[p_vid]
                if p_pt == m_pt:
                    continue
                r_prev = uv_map[ring[(p_idx - 1) % n_ring]]
                r_next = uv_map[ring[(p_idx + 1) % n_ring]]
                if not _in_ccw_wedge(r_prev, p_pt, r_next, m_pt):
                    continue
                if not _in_ccw_wedge(h_next, m_pt, h_prev, p_pt):
                    continue
                if any(_seg_blocks_bridge(m_pt, p_pt, ea, eb) for ea, eb in all_edges):
                    continue
                d2 = (p_pt[0] - m_pt[0]) ** 2 + (p_pt[1] - m_pt[1]) ** 2
                if best_pair is None or d2 < best_pair[0]:
                    best_pair = (d2, m_idx, p_idx)
            if best_pair is not None and m_idx == max_idx:
                break

        if best_pair is None:
            m_idx = max_idx
            m_pt = uv_map[hole[m_idx]]
            p_idx = min(
                range(n_ring),
                key=lambda i: (uv_map[ring[i]][0] - m_pt[0]) ** 2 + (uv_map[ring[i]][1] - m_pt[1]) ** 2,
            )
        else:
            _, m_idx, p_idx = best_pair

        m_vid = hole[m_idx]
        ordered_hole = hole[m_idx:] + hole[:m_idx] + [m_vid]
        ring = ring[: p_idx + 1] + ordered_hole + ring[p_idx:]

    return ring


def _ear_clip_2d(ring_vids: list[int], uv_map: dict[int, Vec2]) -> list[tuple[int, int, int]]:
    """Triangulate a simple 2D polygon (including coincident hole-bridge rings) via ear clipping."""
    _fast = _cdt_loops_2d(ring_vids, [], uv_map)  # constrained Delaunay when shapely is installed
    if _fast is not None:
        return _fast
    poly = list(ring_vids)
    cleaned: list[int] = []
    for vid in poly:
        if not cleaned or cleaned[-1] != vid:
            cleaned.append(vid)
    if len(cleaned) >= 2 and cleaned[0] == cleaned[-1]:
        cleaned.pop()
    poly = cleaned

    if len(poly) < 3:
        return []
    if _signed_area_2d([uv_map[v] for v in poly]) < 0.0:
        poly.reverse()

    tris: list[tuple[int, int, int]] = []
    guard = 0
    max_iters = max(64, len(poly) * len(poly) * 2)

    while len(poly) > 3 and guard < max_iters:
        guard += 1
        n = len(poly)
        clipped = False
        for i in range(n):
            v_prev = poly[(i - 1) % n]
            v_curr = poly[i]
            v_next = poly[(i + 1) % n]
            if len({v_prev, v_curr, v_next}) < 3:
                continue
            a = uv_map[v_prev]
            b = uv_map[v_curr]
            c = uv_map[v_next]
            area2 = _cross_2d(a, b, c)
            if area2 <= 1e-11:
                continue
            blocked = False
            for j in range(n):
                vj = poly[j]
                if vj in (v_prev, v_curr, v_next):
                    continue
                pj = uv_map[vj]
                if pj == a or pj == b or pj == c:
                    continue
                if _point_in_tri_2d(pj, a, b, c):
                    blocked = True
                    break
            if not blocked:
                tris.append((v_prev, v_curr, v_next))
                poly.pop(i)
                clipped = True
                break
        if not clipped:
            removed_collinear = False
            for i in range(len(poly)):
                v_prev = poly[(i - 1) % len(poly)]
                v_curr = poly[i]
                v_next = poly[(i + 1) % len(poly)]
                if (
                    len({v_prev, v_curr, v_next}) < 3
                    or abs(_cross_2d(uv_map[v_prev], uv_map[v_curr], uv_map[v_next])) <= 1e-11
                ):
                    poly.pop(i)
                    removed_collinear = True
                    break
            if not removed_collinear:
                break

    if (
        len(poly) == 3
        and len(set(poly)) == 3
        and abs(_cross_2d(uv_map[poly[0]], uv_map[poly[1]], uv_map[poly[2]])) > 1e-11
    ):
        tris.append((poly[0], poly[1], poly[2]))
    return tris


# ---------------------------------------------------------------------------
# Watertight Mesh Builder & Diagnostics
# ---------------------------------------------------------------------------


# --- Trimmed-face triangulation and refinement ----------------------------------------------------------------
# Mean deviation allowed between the triangles and the true surface, relative to the face size, and the triangle
# budget per face. Spline surfaces are evaluated in pure Python, so they get a looser setting.
_SAG_REL = 2e-5
_MAX_FACE_TRIS = 20000
_SAG_REL_SPLINE = 5e-5
_MAX_FACE_TRIS_SPLINE = 4000


def _zigzag_sliver(loop: list[int], pts: dict[int, Vec3]) -> list[tuple[int, int, int]] | None:
    """Triangulation for a sliver face (two nearly coincident boundary chains, e.g. a tolerant lens face whose
    outline crosses itself in parameter space): walk both sides from one tip in a zig-zag. Every boundary edge is
    used exactly once, so the mesh stays closed. Returns None when the loop is not a sliver."""
    n = len(loop)
    if n < 3 or len(set(loop)) != n:
        return None
    per = sum(_v_len(_v_sub(pts[loop[i]], pts[loop[(i + 1) % n]])) for i in range(n))
    if per <= 0.0:
        return None
    best: tuple[float, list[tuple[int, int, int]]] | None = None
    step = max(1, n // 120)
    for s0 in range(0, n, step):
        v = loop[s0:] + loop[:s0]
        lo, hi = 0, n - 1
        tris: list[tuple[int, int, int]] = []
        area = 0.0
        while hi - lo >= 2:
            tris.append((v[lo], v[lo + 1], v[hi]))
            lo += 1
            if hi - lo >= 2:
                tris.append((v[lo], v[hi - 1], v[hi]))
                hi -= 1
        for a, b, c in tris:
            area += 0.5 * _v_len(_v_cross(_v_sub(pts[b], pts[a]), _v_sub(pts[c], pts[a])))
        if best is None or area < best[0]:
            best = (area, tris)
    if best is None or best[0] > 0.02 * per * per / (4.0 * math.pi):
        return None
    return best[1]


def _best_plane_uv(ids: list[int], pts: dict[int, Vec3]) -> dict[int, Vec2] | None:
    """2D coordinates of 3D points in their best-fit plane (for triangulating a face whose own parameter
    coordinates are unusable)."""
    try:
        import numpy as _np
    except Exception:  # noqa: BLE001
        return None
    p = _np.asarray([pts[i] for i in ids], dtype=_np.float64)
    c = p.mean(axis=0)
    try:
        _u, _s, vt = _np.linalg.svd(p - c, full_matrices=False)
    except Exception:  # noqa: BLE001
        return None
    q = (p - c) @ vt[:2].T
    return {i: (float(x), float(y)) for i, (x, y) in zip(ids, q)}


_CDT_WHY = [""]


def _cdt_loops_2d(
    outer: list[int], holes: list[list[int]], uv_map: dict[int, Vec2]
) -> list[tuple[int, int, int]] | None:
    _CDT_WHY[0] = ""
    r = _cdt_loops_2d_impl(outer, holes, uv_map)
    if r is None and _CDT_WHY[0].startswith("two vertices"):
        # Consecutive boundary vertices at the same position (a zero-length edge, e.g. two tolerant vertices on
        # one point). Triangulate without the repeats, then hang each repeat on with a zero-area triangle so
        # that its two boundary edges still exist and the neighbouring faces keep matching.
        def _dedupe(ring: list[int]) -> tuple[list[int], list[tuple[int, int]]]:
            kept: list[int] = []
            dropped: list[tuple[int, int]] = []
            for v in ring:
                if kept and uv_map[v] == uv_map[kept[-1]]:
                    dropped.append((kept[-1], v))
                else:
                    kept.append(v)
            while len(kept) >= 2 and uv_map[kept[0]] == uv_map[kept[-1]]:
                dropped.append((kept[-2], kept.pop()))
            return kept, dropped

        rings2 = []
        drops = []
        for ring in [outer] + list(holes):
            k, d = _dedupe(list(ring))
            rings2.append(k)
            drops.append(d)
        if any(drops) and len(rings2[0]) >= 3:
            r = _cdt_loops_2d_impl(rings2[0], [x for x in rings2[1:] if len(x) >= 3], uv_map)
            if r is not None:
                for ring, d in zip(rings2, drops):
                    cur = list(ring)
                    for prev, rep in reversed(d):
                        i = cur.index(prev)
                        nxt = cur[(i + 1) % len(cur)]
                        r.append((prev, rep, nxt))
                        cur.insert(i + 1, rep)
    return r


def _delaunay_flips(
    tris: list[tuple[int, int, int]], ring: list[int], uv_map: dict[int, Vec2]
) -> list[tuple[int, int, int]]:
    """Lawson edge flips: make a triangulation of a polygon constrained Delaunay without moving or adding vertices.

    Ear clipping of a convex outline gives a fan of long slivers; refining those onto a curved surface needs far
    more triangles than refining a Delaunay triangulation. The edges of `ring` (outline and hole bridges) are never
    flipped. Without shapely this gives the same kind of triangulation as _cdt_loops_2d.
    """
    tl = [tuple(t) for t in tris]
    locked = {(a, b) if a < b else (b, a) for a, b in zip(ring, ring[1:] + ring[:1])}

    def _orient(a: int, b: int, c: int) -> float:
        pa, pb, pc = uv_map[a], uv_map[b], uv_map[c]
        return (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0])

    def _d2(a: int, b: int) -> float:
        pa, pb = uv_map[a], uv_map[b]
        return (pa[0] - pb[0]) ** 2 + (pa[1] - pb[1]) ** 2

    def _should_flip(a: int, b: int, c: int, d: int) -> bool:
        """d lies inside the circumcircle of (a, b, c); on the circle (cocircular points, e.g. a circular outline,
        where every triangulation is Delaunay) the shorter diagonal c-d wins, which avoids a fan of slivers."""
        pa, pb, pc, pd = uv_map[a], uv_map[b], uv_map[c], uv_map[d]
        rows = []
        for p in (pa, pb, pc):
            dx, dy = p[0] - pd[0], p[1] - pd[1]
            rows.append((dx, dy, dx * dx + dy * dy))
        (ax, ay, a2), (bx, by, b2), (cx, cy, c2) = rows
        det = ax * (by * c2 - b2 * cy) - ay * (bx * c2 - b2 * cx) + a2 * (bx * cy - by * cx)
        det *= 1.0 if _orient(a, b, c) > 0.0 else -1.0
        eps = 1e-9 * max(abs(a2), abs(b2), abs(c2), 1e-300) ** 2
        if det > eps:
            return True
        return det > -eps and _d2(c, d) < (1.0 - 1e-9) * _d2(a, b)

    e2t: dict[tuple[int, int], list[int]] = {}

    def _key(a: int, b: int) -> tuple[int, int]:
        return (a, b) if a < b else (b, a)

    for ti, (a, b, c) in enumerate(tl):
        for e in (_key(a, b), _key(b, c), _key(c, a)):
            e2t.setdefault(e, []).append(ti)
    stack = [e for e, ts in e2t.items() if len(ts) == 2 and e not in locked]
    guard = 20 * len(tl) + 100
    while stack and guard > 0:
        guard -= 1
        e = stack.pop()
        ts = e2t.get(e)
        if ts is None or len(ts) != 2 or e in locked:
            continue
        t1, t2 = tl[ts[0]], tl[ts[1]]
        a, b = e
        c = next(v for v in t1 if v not in e)
        d = next(v for v in t2 if v not in e)
        if c == d or not _should_flip(a, b, c, d):
            continue
        # the quad a-c-b-d must be strictly convex for the flip to give two valid triangles
        if _orient(c, d, a) * _orient(c, d, b) >= 0.0 or _orient(a, b, c) * _orient(a, b, d) >= 0.0:
            continue
        s1 = 1.0 if _orient(*t1) > 0.0 else -1.0
        n1 = (c, d, a) if _orient(c, d, a) * s1 > 0.0 else (d, c, a)
        n2 = (d, c, b) if _orient(d, c, b) * s1 > 0.0 else (c, d, b)
        i1, i2 = ts
        for tri in (t1, t2):
            for k in (_key(tri[0], tri[1]), _key(tri[1], tri[2]), _key(tri[2], tri[0])):
                lst = e2t.get(k)
                if lst is not None:
                    for ti in (i1, i2):
                        if ti in lst:
                            lst.remove(ti)
                    if not lst:
                        del e2t[k]
        tl[i1], tl[i2] = n1, n2
        for ti, tri in ((i1, n1), (i2, n2)):
            for k in (_key(tri[0], tri[1]), _key(tri[1], tri[2]), _key(tri[2], tri[0])):
                e2t.setdefault(k, []).append(ti)
                if k not in locked and k != _key(c, d):
                    stack.append(k)
    return [tuple(t) for t in tl]  # type: ignore[misc]


def _triangulate_loops_2d(
    outer: list[int], holes: list[list[int]], uv_map: dict[int, Vec2]
) -> list[tuple[int, int, int]] | None:
    """Constrained Delaunay triangulation: with shapely when installed, otherwise ear clipping plus edge flips."""
    tris = _cdt_loops_2d(outer, holes, uv_map)
    if tris is None:
        combined = _bridge_holes_2d(outer, holes, uv_map) if holes else outer
        tris = _ear_clip_2d(combined, uv_map) or None
        if tris:
            tris = _delaunay_flips(tris, combined, uv_map)
    return tris


def _cdt_loops_2d_impl(
    outer: list[int], holes: list[list[int]], uv_map: dict[int, Vec2]
) -> list[tuple[int, int, int]] | None:
    """Constrained Delaunay triangulation of a polygon with holes (shapely / GEOS). Every boundary vertex is kept,
    also collinear ones, so neighbouring faces still share their edge vertices. Returns None when shapely is not
    installed or the result fails the checks (then the caller falls back to the ear clipper)."""
    try:
        import numpy as _np
        import shapely as _sh
    except Exception:  # noqa: BLE001
        return None

    def _clean(ring: list[int]) -> list[int]:
        out: list[int] = []
        for v in ring:
            if not out or out[-1] != v:
                out.append(v)
        if len(out) >= 2 and out[0] == out[-1]:
            out.pop()
        return out

    rings = [_clean(outer)] + [_clean(h) for h in holes]
    if len(rings[0]) < 3:
        return None
    rings = [rings[0]] + [r for r in rings[1:] if len(r) >= 3]
    ids = [v for r in rings for v in r]
    if len(set(ids)) != len(ids):
        _CDT_WHY[0] = "repeated vertex in loops"
        return None
    pts = _np.asarray([uv_map[v] for v in ids], dtype=_np.float64)
    lo = pts.min(axis=0)
    span = pts.max(axis=0) - lo
    span[span < 1e-300] = 1.0
    npts = (pts - lo) / span
    key = {(float(x), float(y)): v for (x, y), v in zip(npts, ids)}
    if len(key) != len(ids):
        _CDT_WHY[0] = "two vertices at the same uv"
        return None
    try:
        off = 0
        rr = []
        for r in rings:
            rr.append(npts[off : off + len(r)])
            off += len(r)
        poly = _sh.Polygon(rr[0], rr[1:])
        if not poly.is_valid:
            from shapely.validation import explain_validity as _xv

            _CDT_WHY[0] = "invalid polygon: " + _xv(poly)[:60]
            return None
        coll = _sh.constrained_delaunay_triangles(poly)
        co = _sh.get_coordinates(coll)
    except Exception:  # noqa: BLE001
        return None
    if len(co) < 4 or len(co) % 4 != 0:
        return None
    tri = co.reshape(-1, 4, 2)[:, :3, :]
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    got = float(
        _np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])).sum() * 0.5
    )
    want = float(poly.area)
    if want <= 0.0 or abs(got - want) > 1e-9 * max(want, 1e-12) + 1e-15:
        _CDT_WHY[0] = "area mismatch"
        return None
    out: list[tuple[int, int, int]] = []
    used: set[int] = set()
    for t in tri:
        try:
            i, j, k = (key[(float(p[0]), float(p[1]))] for p in t)
        except KeyError:
            _CDT_WHY[0] = "triangle vertex not a boundary vertex"
            return None
        if i == j or j == k or i == k:
            return None
        out.append((i, j, k))
        used.update((i, j, k))
    if len(used) != len(ids):
        _CDT_WHY[0] = "boundary vertex unused"
        return None
    # GEOS can return zero-area triangles (p, q, r) when r lies exactly on the chord p-q (collinear boundary
    # samples). Remove each one by splitting the triangle on the other side of p-q at r.
    pt = {v: (float(x), float(y)) for (x, y), v in zip(npts, ids)}

    def _cr(i: int, j: int, k: int) -> float:
        return (pt[j][0] - pt[i][0]) * (pt[k][1] - pt[i][1]) - (pt[j][1] - pt[i][1]) * (pt[k][0] - pt[i][0])

    def _d2(i: int, j: int) -> float:
        return (pt[j][0] - pt[i][0]) ** 2 + (pt[j][1] - pt[i][1]) ** 2

    for _guard in range(4 * len(out) + 16):
        bad = next(
            (n for n, (i, j, k) in enumerate(out) if abs(_cr(i, j, k)) <= 1e-12 * max(_d2(i, j), _d2(j, k), _d2(k, i))),
            None,
        )
        if bad is None:
            break
        i, j, k = out.pop(bad)
        # longest edge is the chord p-q; r is the vertex lying on it
        p, q, r = max(((i, j, k), (j, k, i), (k, i, j)), key=lambda t: _d2(t[0], t[1]))
        nb = next((n for n, t in enumerate(out) if p in t and q in t), None)
        if nb is not None:
            t = out.pop(nb)
            out.append(tuple(r if x == p else x for x in t))  # type: ignore[arg-type]
            out.append(tuple(r if x == q else x for x in t))  # type: ignore[arg-type]
    else:
        return None
    return out


def _refine_sag(
    tris: list[tuple[int, int, int]],
    uv: dict[int, Vec2],
    pos: dict[int, Vec3],
    locked: set[tuple[int, int]],
    eval_fn: Any,
    alloc: Any,
    tol: float,
    max_tris: int = 0,
) -> list[tuple[int, int, int]]:
    """Refine a face triangulation until it follows the true surface.

    Each triangle is tested at its centroid and its three edge midpoints against the surface. The triangle with
    the largest (deviation x area) is taken first and its longest edge is split at the parametric midpoint
    (longest-edge bisection, so triangles cannot degenerate). Boundary edges are locked and never split, so
    neighbouring faces keep sharing their vertices. Stops when the area-weighted mean deviation is below `tol`
    or the triangle budget is used."""
    import heapq

    max_tris = max_tris or _MAX_FACE_TRIS
    tl: list[tuple[int, int, int] | None] = list(tris)
    e2t: dict[tuple[int, int], set[int]] = {}

    def _ek(a: int, b: int) -> tuple[int, int]:
        return (a, b) if a < b else (b, a)

    def _add(ti: int) -> None:
        a, b, c = tl[ti]  # type: ignore[misc]
        for e in (_ek(a, b), _ek(b, c), _ek(c, a)):
            e2t.setdefault(e, set()).add(ti)

    def _rem(ti: int) -> None:
        a, b, c = tl[ti]  # type: ignore[misc]
        for e in (_ek(a, b), _ek(b, c), _ek(c, a)):
            st = e2t.get(e)
            if st is not None:
                st.discard(ti)
                if not st:
                    del e2t[e]
        tl[ti] = None

    # Boundary vertices come from the edge curves and can sit off the surface by the curve fit tolerance.
    # Deviation is measured between points that are all on the surface.
    spos: dict[int, Vec3] = {}

    def _sp(n: int) -> Vec3:
        p = spos.get(n)
        if p is None:
            p = eval_fn(uv[n][0], uv[n][1])
            spos[n] = p
        return p

    mid: dict[tuple[int, int], tuple[Vec3, Vec2, float, float]] = {}  # edge -> (surface point, uv, deviation, length)

    def _mid(e: tuple[int, int]) -> tuple[Vec3, Vec2, float, float]:
        got = mid.get(e)
        if got is None:
            a, b = e
            pa, pb = _sp(a), _sp(b)
            um = (0.5 * (uv[a][0] + uv[b][0]), 0.5 * (uv[a][1] + uv[b][1]))
            pm = eval_fn(um[0], um[1])
            got = (pm, um, _v_len(_v_sub(pm, _v_scale(_v_add(pa, pb), 0.5))), _v_len(_v_sub(pa, pb)))
            mid[e] = got
        return got

    heap: list[tuple[float, int]] = []
    tcost: dict[int, float] = {}
    pending = 0.0
    alive = 0
    area_total = 0.0

    def _enter(ti: int, count_area: bool = False) -> None:
        nonlocal pending, alive, area_total
        _add(ti)
        alive += 1
        a, b, c = tl[ti]  # type: ignore[misc]
        pa, pb, pc = _sp(a), _sp(b), _sp(c)
        ar = 0.5 * _v_len(_v_cross(_v_sub(pb, pa), _v_sub(pc, pa)))
        if count_area:
            area_total += ar
        uc = ((uv[a][0] + uv[b][0] + uv[c][0]) / 3.0, (uv[a][1] + uv[b][1] + uv[c][1]) / 3.0)
        dev = _v_len(_v_sub(eval_fn(uc[0], uc[1]), _v_scale(_v_add(_v_add(pa, pb), pc), 1.0 / 3.0)))
        for e in (_ek(a, b), _ek(b, c), _ek(c, a)):
            if e not in locked:
                dev = max(dev, _mid(e)[2])
        cst = dev * ar
        tcost[ti] = cst
        pending += cst
        if cst > 0.0:
            heapq.heappush(heap, (-cst, ti))

    def _leave(ti: int) -> None:
        nonlocal pending, alive
        pending -= tcost.pop(ti, 0.0)
        alive -= 1
        _rem(ti)

    def _split_edge(e: tuple[int, int]) -> None:
        pm, um, _dev, _ln = _mid(e)
        ea, eb = e
        m = alloc(pm, um)
        uv[m] = um
        pos[m] = pm
        spos[m] = pm
        for tj in list(e2t.get(e, ())):
            x, y, z = tl[tj]  # type: ignore[misc]
            _leave(tj)
            for t2 in (tuple(m if q == ea else q for q in (x, y, z)), tuple(m if q == eb else q for q in (x, y, z))):
                tl.append(t2)  # type: ignore[arg-type]
                _enter(len(tl) - 1)
        mid.pop(e, None)

    for i in range(len(tl)):
        _enter(i, True)
    # An interior edge between two boundary vertices is a chord of the boundary. The neighbouring face can
    # contain the very same chord (both faces cut the same corner), and then the two faces touch along a
    # zero-volume flap and the mesh is no longer manifold. On a curved face always split such chords.
    bnd = {n for e in locked for n in e}
    for e in [e for e in list(e2t.keys()) if e not in locked and e[0] in bnd and e[1] in bnd]:
        if e in e2t:
            _split_edge(e)
    budget = tol * max(area_total, 1e-300)
    while heap and alive < max_tris and pending > budget:
        _neg, ti = heapq.heappop(heap)
        t = tl[ti]
        if t is None:
            continue
        a, b, c = t
        cand = [e for e in (_ek(a, b), _ek(b, c), _ek(c, a)) if e not in locked]
        if not cand:
            # only boundary edges: put one point in the middle
            uc = ((uv[a][0] + uv[b][0] + uv[c][0]) / 3.0, (uv[a][1] + uv[b][1] + uv[c][1]) / 3.0)
            pc = eval_fn(uc[0], uc[1])
            m = alloc(pc, uc)
            uv[m] = uc
            pos[m] = pc
            spos[m] = pc
            _leave(ti)
            for t2 in ((a, b, m), (b, c, m), (c, a, m)):
                tl.append(t2)
                _enter(len(tl) - 1)
            continue
        _split_edge(max(cand, key=lambda q: _mid(q)[3]))
    return [t for t in tl if t is not None]


_SPAN_SEGS = 8  # samples per knot span of a spline edge


@dataclass
class MeshDiagnostics:
    vertex_count: int
    face_count: int
    edge_count: int
    boundary_edges: int
    non_manifold_edges: int
    euler_chi: int
    signed_volume_mm3: float
    is_watertight_manifold: bool
    is_open_sheet: bool = False


@dataclass
class MeshResult:
    name: str
    vertices: list[Vec3]
    faces: list[tuple[int, int, int]]
    warnings: list[str]
    diagnostics: MeshDiagnostics
    entity_type: str = "3DSOLID"
    section: str = "ENTITIES"
    handle: str = ""
    source_format: str = "sat"
    # Volume between the triangles and the true analytic surfaces (cylinder, cone, sphere, torus).
    # Add it to the mesh volume to remove the faceting bias (a 256-gon is 0.01 % smaller than its circle).
    volume_correction: float = 0.0


def compute_mesh_diagnostics(
    vertices: list[Vec3],
    faces: list[tuple[int, int, int]],
    is_open_sheet: bool = False,
) -> MeshDiagnostics:
    edge_counts: dict[tuple[int, int], int] = {}
    vol6 = 0.0
    for i0, i1, i2 in faces:
        p0, p1, p2 = vertices[i0], vertices[i1], vertices[i2]
        vol6 += _v_dot(p0, _v_cross(p1, p2))
        for u, v in ((i0, i1), (i1, i2), (i2, i0)):
            ek = (u, v) if u < v else (v, u)
            edge_counts[ek] = edge_counts.get(ek, 0) + 1

    V = len(vertices)
    F = len(faces)
    E = len(edge_counts)
    boundary = sum(1 for c in edge_counts.values() if c == 1)
    non_manifold = sum(1 for c in edge_counts.values() if c > 2)
    chi = V - E + F
    return MeshDiagnostics(
        vertex_count=V,
        face_count=F,
        edge_count=E,
        boundary_edges=boundary,
        non_manifold_edges=non_manifold,
        euler_chi=chi,
        signed_volume_mm3=0.0 if is_open_sheet else vol6 / 6.0,
        is_watertight_manifold=(F > 0 and boundary == 0 and non_manifold == 0),
        is_open_sheet=is_open_sheet,
    )


def _resolve_vertex_positions(model: AcisModel, subtype_table: list[list[Any]]) -> dict[int, Vec3]:
    """Repair stale vertex point coordinates when >=2 incident curves agree on a consensus endpoint."""
    raw_pts: dict[int, Vec3] = {}
    for vid, rec in model.records.items():
        if _is_vertex_type(rec.entity_type):
            pt_ref = _find_ref_by_type(model, rec, "point")
            if pt_ref is not None and pt_ref in model.records:
                coords = _payload_floats_and_vecs(model.records[pt_ref])
                if len(coords) >= 3:
                    raw_pts[vid] = (coords[0], coords[1], coords[2])

    candidates: dict[int, list[tuple[int, Vec3]]] = {}
    for eid, erec in model.records.items():
        if not _is_edge_type(erec.entity_type):
            continue
        payload = _strip_entity_header(erec)
        v_refs: list[tuple[int, int]] = []
        for idx_i, tok in enumerate(payload):
            if _is_ref(tok):
                rid = tok[1]
                if rid >= 0 and rid in model.records and _is_vertex_type(model.records[rid].entity_type):
                    v_refs.append((idx_i, rid))
                    if len(v_refs) == 2:
                        break
        if len(v_refs) < 2:
            continue
        (i0, v0), (i1, v1) = v_refs[0], v_refs[1]
        if v0 == v1 or v0 not in raw_pts or v1 not in raw_pts:
            continue
        curve_ref = next(
            (
                r
                for r in _payload_refs(erec)
                if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-curve")
            ),
            None,
        )
        if curve_ref is None:
            continue
        crec = model.records[curve_ref]
        ctype = crec.entity_type
        if ctype == "straight-curve":
            t0 = (
                float(payload[i0 + 1])
                if (i0 + 1 < i1 and isinstance(payload[i0 + 1], (int, float)) and not isinstance(payload[i0 + 1], bool))
                else None
            )
            t1 = (
                float(payload[i1 + 1])
                if (
                    i1 + 1 < len(payload)
                    and isinstance(payload[i1 + 1], (int, float))
                    and not isinstance(payload[i1 + 1], bool)
                )
                else None
            )
            nums = _payload_floats_and_vecs(crec)
            if t0 is not None and t1 is not None and abs(t1 - t0) > 1e-12 and len(nums) >= 6:
                orig = (nums[0], nums[1], nums[2])
                dvec = (nums[3], nums[4], nums[5])
                if _v_len(dvec) > 1e-12:
                    c0 = _v_add(orig, _v_scale(dvec, t0))
                    c1 = _v_add(orig, _v_scale(dvec, t1))
                    candidates.setdefault(v0, []).append((eid, c0))
                    candidates.setdefault(v1, []).append((eid, c1))
        elif ctype == "intcurve-curve":
            bsc = parse_acis_bspline_curve(crec.tokens, subtype_table)
            if bsc is not None:
                c0 = eval_bspline_curve(bsc, bsc.u_min)
                c1 = eval_bspline_curve(bsc, bsc.u_max)
                p0, p1 = raw_pts[v0], raw_pts[v1]
                d_fwd = _v_len(_v_sub(c0, p0)) + _v_len(_v_sub(c1, p1))
                d_rev = _v_len(_v_sub(c0, p1)) + _v_len(_v_sub(c1, p0))
                if d_fwd <= d_rev:
                    candidates.setdefault(v0, []).append((eid, c0))
                    candidates.setdefault(v1, []).append((eid, c1))
                else:
                    candidates.setdefault(v0, []).append((eid, c1))
                    candidates.setdefault(v1, []).append((eid, c0))

    resolved = dict(raw_pts)
    tol = 1e-3
    for vid, cands in candidates.items():
        if len(cands) < 2:
            continue
        p_raw = raw_pts[vid]
        if all(_v_len(_v_sub(pt, p_raw)) <= tol for _, pt in cands):
            continue
        # Cluster candidate endpoints from distinct edges that agree within tolerance
        best_cluster: list[Vec3] = []
        best_edges: set[int] = set()
        for _, seed_pt in cands:
            cluster_pts: list[Vec3] = []
            cluster_edges: set[int] = set()
            for eid, pt in cands:
                if _v_len(_v_sub(pt, seed_pt)) <= tol:
                    cluster_pts.append(pt)
                    cluster_edges.add(eid)
            if len(cluster_edges) > len(best_edges):
                best_edges = cluster_edges
                best_cluster = cluster_pts
        if len(best_edges) >= 2:
            n_c = float(len(best_cluster))
            mean_pt = (
                sum(p[0] for p in best_cluster) / n_c,
                sum(p[1] for p in best_cluster) / n_c,
                sum(p[2] for p in best_cluster) / n_c,
            )
            if _v_len(_v_sub(mean_pt, p_raw)) > tol:
                resolved[vid] = mean_pt
    return resolved


def tessellate_acis_model(
    model: AcisModel,
    name: str = "ACIS_Solid",
    angular_segments: int = 32,
    entity_type: str = "3DSOLID",
    section: str = "ENTITIES",
    handle: str = "",
    apply_header_units: bool = True,
) -> MeshResult:
    """Tessellate all analytic B-Rep shells in an AcisModel into a triangle mesh."""
    all_vertices: list[Vec3] = []
    all_faces: list[tuple[int, int, int]] = []
    vol_corr = [0.0]  # volume between the triangles and the true curved surfaces
    warnings: list[str] = []
    # ACIS header unit -> mm. AutoCAD ignores this unit for DXF 3DSOLIDs (coordinates are drawing units),
    # so callers that need DXF-consistent coordinates pass apply_header_units=False.
    units_mm = float(model.header.units_scale_mm or 1.0) if apply_header_units else 1.0
    saw_double_sided = False
    saw_single_sided = False
    subtype_table = build_acis_subtype_table(model.records)
    resolved_pts = _resolve_vertex_positions(model, subtype_table)

    def _get_point(vertex_rec_id: int) -> Vec3:
        if vertex_rec_id in resolved_pts:
            return resolved_pts[vertex_rec_id]
        vrec = model.records[vertex_rec_id]
        pt_ref = _find_ref_by_type(model, vrec, "point")
        if pt_ref is None:
            raise ValueError(f"Vertex ${vertex_rec_id} missing point ref")
        prec = model.records[pt_ref]
        coords = _payload_floats_and_vecs(prec)
        if len(coords) < 3:
            raise ValueError(f"Point ${pt_ref} missing 3D coordinates")
        return (coords[0], coords[1], coords[2])

    def _collect_bodies() -> list[int]:
        return [idx for idx, r in sorted(model.records.items()) if r.entity_type == "body"]

    def _walk_linked(start_id: int | None, expected_type: str, next_ref_slot: int = 0) -> list[int]:
        """Walk an ACIS singly-linked list using the canonical next-sibling payload ref slot."""
        out: list[int] = []
        seen: set[int] = set()
        cur = start_id

        def _matches_type(et: str) -> bool:
            if expected_type == "coedge":
                return _is_coedge_type(et)
            if expected_type == "edge":
                return _is_edge_type(et)
            if expected_type == "vertex":
                return _is_vertex_type(et)
            return et == expected_type

        while cur is not None and cur >= 0 and cur in model.records and cur not in seen:
            seen.add(cur)
            rec = model.records[cur]
            if not _matches_type(rec.entity_type):
                break
            out.append(cur)
            prefs = _payload_refs(rec)
            nxt = prefs[next_ref_slot] if len(prefs) > next_ref_slot else -1
            if nxt >= 0 and nxt in model.records and _matches_type(model.records[nxt].entity_type):
                cur = nxt
            else:
                cur = None
        return out

    def _collect_shell_faces(shell_id: int) -> list[int]:
        srec = model.records[shell_id]
        face_ids: list[int] = []
        seen_faces: set[int] = set()

        def _add_face_chain(head: int | None) -> None:
            for fid in _walk_linked(head, "face", next_ref_slot=0):
                if fid not in seen_faces:
                    seen_faces.add(fid)
                    face_ids.append(fid)

        _add_face_chain(_find_ref_by_type(model, srec, "face"))

        # Recursively traverse subshell hierarchies if present
        seen_sub: set[int] = set()
        sub_stack: list[int] = []
        sub_head = _find_ref_by_type(model, srec, "subshell")
        if sub_head is not None:
            sub_stack.append(sub_head)
        while sub_stack:
            sub_id = sub_stack.pop()
            if sub_id < 0 or sub_id in seen_sub or sub_id not in model.records:
                continue
            seen_sub.add(sub_id)
            sub_rec = model.records[sub_id]
            if sub_rec.entity_type != "subshell":
                continue
            _add_face_chain(_find_ref_by_type(model, sub_rec, "face"))
            for r in _payload_refs(sub_rec):
                if r >= 0 and r not in seen_sub and r in model.records and model.records[r].entity_type == "subshell":
                    sub_stack.append(r)

        return face_ids

    def _tessellate_shell(
        shell_id: int,
        mat: tuple[Vec3, Vec3, Vec3],
        trans: Vec3,
        scale: float,
        flip_winding: bool,
        target_verts: list[Vec3] | None = None,
        target_faces: list[tuple[int, int, int]] | None = None,
    ) -> None:
        nonlocal saw_double_sided, saw_single_sided
        face_ids = _collect_shell_faces(shell_id)
        if not face_ids:
            return

        local_verts: list[Vec3] = []
        local_faces: list[tuple[int, int, int]] = []
        vertex_to_vid: dict[int, int] = {}
        edge_to_vids: dict[int, list[int]] = {}

        def _alloc_vert(pos: Vec3) -> int:
            vid = len(local_verts)
            local_verts.append(pos)
            return vid

        def _vid_for_vertex(v_rec_id: int) -> int:
            if v_rec_id not in vertex_to_vid:
                vertex_to_vid[v_rec_id] = _alloc_vert(_get_point(v_rec_id))
            return vertex_to_vid[v_rec_id]

        def _parse_edge_endpoints_and_params(
            erec: AcisRecord,
        ) -> tuple[int | None, int | None, float | None, float | None]:
            """Extract (v_start_rec, v_end_rec, t0, t1) directly from ACIS edge payload tokens."""
            payload = _strip_entity_header(erec)
            v_refs: list[tuple[int, int]] = []
            for pos_i, tok in enumerate(payload):
                if _is_ref(tok):
                    rid = tok[1]
                    if rid >= 0 and rid in model.records and _is_vertex_type(model.records[rid].entity_type):
                        v_refs.append((pos_i, rid))
                        if len(v_refs) == 2:
                            break
            if len(v_refs) < 2:
                if len(v_refs) == 1:
                    return v_refs[0][1], v_refs[0][1], None, None
                return None, None, None, None

            idx0, v0 = v_refs[0]
            idx1, v1 = v_refs[1]
            t0: float | None = None
            t1: float | None = None
            if (
                idx0 + 1 < idx1
                and isinstance(payload[idx0 + 1], (int, float))
                and not isinstance(payload[idx0 + 1], bool)
            ):
                t0 = float(payload[idx0 + 1])
            if (
                idx1 + 1 < len(payload)
                and isinstance(payload[idx1 + 1], (int, float))
                and not isinstance(payload[idx1 + 1], bool)
            ):
                t1 = float(payload[idx1 + 1])
            return v0, v1, t0, t1

        def _discretize_edge(edge_id: int) -> list[int]:
            """Return vertex IDs ordered strictly from edge.v_start to edge.v_end."""
            if edge_id in edge_to_vids:
                return edge_to_vids[edge_id]
            erec = model.records[edge_id]
            v_start_rec, v_end_rec, t0_raw, t1_raw = _parse_edge_endpoints_and_params(erec)
            if v_start_rec is None or v_end_rec is None:
                edge_to_vids[edge_id] = []
                return []

            v_start_id = _vid_for_vertex(v_start_rec)
            v_end_id = _vid_for_vertex(v_end_rec)

            curve_ref = None
            for r in _payload_refs(erec):
                if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-curve"):
                    curve_ref = r
                    break

            # Degenerate zero-length apex edge (e.g., cone tip vertex with curve == $-1)
            if curve_ref is None:
                vids = [v_start_id] if v_start_rec == v_end_rec else [v_start_id, v_end_id]
                edge_to_vids[edge_id] = vids
                return vids

            crec = model.records[curve_ref]
            if crec.entity_type == "straight-curve":
                vids = [v_start_id, v_end_id]
                edge_to_vids[edge_id] = vids
                return vids

            if crec.entity_type == "ellipse-curve":
                nums = _payload_floats_and_vecs(crec)
                if len(nums) < 10:
                    vids = [v_start_id, v_end_id]
                    edge_to_vids[edge_id] = vids
                    return vids
                center = (nums[0], nums[1], nums[2])
                normal = _v_norm((nums[3], nums[4], nums[5]))
                major = (nums[6], nums[7], nums[8])
                ratio = float(nums[9])
                minor = _v_scale(_v_cross(normal, major), ratio)

                def _eval_ellipse(ang: float) -> Vec3:
                    return _v_add(center, _v_add(_v_scale(major, math.cos(ang)), _v_scale(minor, math.sin(ang))))

                u_len = max(_v_len(major), 1e-12)
                v_len = max(_v_len(minor), 1e-12)
                u_dir = _v_scale(major, 1.0 / u_len)
                v_dir = _v_scale(minor, 1.0 / v_len)

                def _param_at(pt: Vec3) -> float:
                    rel = _v_sub(pt, center)
                    return math.atan2(_v_dot(rel, v_dir) / v_len, _v_dot(rel, u_dir) / u_len)

                edge_fwd = _sense_is_forward(erec, True)
                p_start = local_verts[v_start_id]
                p_end = local_verts[v_end_id]

                if t0_raw is not None and t1_raw is not None and abs(t1_raw - t0_raw) > 1e-9:
                    if v_start_rec == v_end_rec:
                        t0, t1 = (t0_raw, t1_raw) if edge_fwd else (t1_raw, t0_raw)
                    else:
                        d_fwd = _v_len(_v_sub(_eval_ellipse(t0_raw), p_start)) + _v_len(
                            _v_sub(_eval_ellipse(t1_raw), p_end)
                        )
                        d_rev = _v_len(_v_sub(_eval_ellipse(t1_raw), p_start)) + _v_len(
                            _v_sub(_eval_ellipse(t0_raw), p_end)
                        )
                        t0, t1 = (t0_raw, t1_raw) if d_fwd <= d_rev else (t1_raw, t0_raw)
                else:
                    t0 = _param_at(p_start)
                    if v_start_rec == v_end_rec:
                        t1 = t0 + (2.0 * math.pi if edge_fwd else -2.0 * math.pi)
                    else:
                        t1 = _param_at(p_end)
                        if edge_fwd:
                            if t1 <= t0 + 1e-9:
                                t1 += 2.0 * math.pi
                        else:
                            if t1 >= t0 - 1e-9:
                                t1 -= 2.0 * math.pi

                dt = t1 - t0
                is_full_loop = (v_start_rec == v_end_rec) and (abs(abs(dt) - 2.0 * math.pi) < 1e-3)
                n_seg = (
                    angular_segments if is_full_loop else max(4, round(angular_segments * abs(dt) / (2.0 * math.pi)))
                )
                vids = [v_start_id]
                for step in range(1, n_seg):
                    ang = t0 + dt * (step / n_seg)
                    vids.append(_alloc_vert(_eval_ellipse(ang)))
                vids.append(v_start_id if is_full_loop else v_end_id)
                edge_to_vids[edge_id] = vids
                return vids

            if crec.entity_type == "intcurve-curve":
                bsc = parse_acis_bspline_curve(crec.tokens, subtype_table)
                if bsc is not None:
                    p_start = local_verts[v_start_id]
                    p_end = local_verts[v_end_id]
                    edge_fwd = _sense_is_forward(erec, True)
                    if bsc.degree <= 1 and len(bsc.poles) <= 2 and v_start_rec != v_end_rec:
                        vids = [v_start_id, v_end_id]
                        edge_to_vids[edge_id] = vids
                        return vids

                    # Determine parameter interval [t0, t1] matching v_start -> v_end
                    if (
                        t0_raw is not None
                        and t1_raw is not None
                        and abs(t1_raw - t0_raw) > 1e-9
                        and t0_raw >= bsc.u_min - 1e-4
                        and t1_raw <= bsc.u_max + 1e-4
                    ):
                        if v_start_rec == v_end_rec:
                            t0, t1 = (t0_raw, t1_raw) if edge_fwd else (t1_raw, t0_raw)
                        else:
                            d_fwd = _v_len(_v_sub(eval_bspline_curve(bsc, t0_raw), p_start)) + _v_len(
                                _v_sub(eval_bspline_curve(bsc, t1_raw), p_end)
                            )
                            d_rev = _v_len(_v_sub(eval_bspline_curve(bsc, t1_raw), p_start)) + _v_len(
                                _v_sub(eval_bspline_curve(bsc, t0_raw), p_end)
                            )
                            t0, t1 = (t0_raw, t1_raw) if d_fwd <= d_rev else (t1_raw, t0_raw)
                    else:
                        if v_start_rec == v_end_rec:
                            t0, t1 = (bsc.u_min, bsc.u_max) if edge_fwd else (bsc.u_max, bsc.u_min)
                        else:
                            # Sample curve to locate closest parameters for p_start and p_end
                            n_probe = max(32, len(bsc.poles) * 6)
                            probe_ts = [bsc.u_min + (bsc.u_max - bsc.u_min) * (k / n_probe) for k in range(n_probe + 1)]
                            probe_ps = [eval_bspline_curve(bsc, tk) for tk in probe_ts]
                            t0 = probe_ts[min(range(len(probe_ts)), key=lambda k: _v_len(_v_sub(probe_ps[k], p_start)))]
                            t1 = probe_ts[min(range(len(probe_ts)), key=lambda k: _v_len(_v_sub(probe_ps[k], p_end)))]
                            if abs(t1 - t0) < 1e-7:
                                t0, t1 = (bsc.u_min, bsc.u_max) if edge_fwd else (bsc.u_max, bsc.u_min)

                    is_closed_loop = v_start_rec == v_end_rec
                    if bsc.degree <= 1 and not is_closed_loop:
                        # Piecewise linear B-spline: sample at distinct internal knots
                        lo_t, hi_t = min(t0, t1), max(t0, t1)
                        mid_ks = [k for k in bsc.distinct_knots if lo_t + 1e-7 < k < hi_t - 1e-7]
                        if t1 < t0:
                            mid_ks.reverse()
                        vids = [v_start_id] + [_alloc_vert(eval_bspline_curve(bsc, k)) for k in mid_ks] + [v_end_id]
                    else:
                        # Sample every knot span separately. Sampling the whole curve uniformly in parameter left
                        # short spans of an unevenly knotted intersection curve (terrain cut by a plane) without a
                        # sample, and the boundary was cut short.
                        lo_t, hi_t = min(t0, t1), max(t0, t1)
                        brk = [lo_t] + [k for k in bsc.distinct_knots if lo_t + 1e-9 < k < hi_t - 1e-9] + [hi_t]
                        ts: list[float] = []
                        for k0, k1 in itertools.pairwise(brk):
                            for step in range(_SPAN_SEGS):
                                ts.append(k0 + (k1 - k0) * (step / _SPAN_SEGS))
                        ts = ts[1:]
                        if t1 < t0:
                            ts.reverse()
                        vids = [v_start_id]
                        for tk in ts:
                            vids.append(_alloc_vert(eval_bspline_curve(bsc, tk)))
                        vids.append(v_start_id if is_closed_loop else v_end_id)
                    edge_to_vids[edge_id] = vids
                    return vids

            warnings.append(f"Unsupported curve '{crec.entity_type}' on edge ${edge_id}; falling back to chord.")
            vids = [v_start_id, v_end_id]
            edge_to_vids[edge_id] = vids
            return vids

        def _extract_face_loops_with_uv(face_id: int) -> tuple[list[list[int]], list[list[Vec2 | None]], list[int]]:
            """Return (loops_vids, loops_pcurve_uvs, degenerate_apex_vids) for an ACIS face."""
            frec = model.records[face_id]
            loop_head = _find_ref_by_type(model, frec, "loop")
            loop_ids = _walk_linked(loop_head, "loop", next_ref_slot=0)
            loops_out: list[list[int]] = []
            loops_uv_out: list[list[Vec2 | None]] = []
            apex_vids: list[int] = []
            for lid in loop_ids:
                lrec = model.records[lid]
                co_start = _find_ref_by_type(model, lrec, "coedge")
                if co_start is None:
                    continue
                co_ring = _walk_linked(co_start, "coedge", next_ref_slot=0)
                loop_vids: list[int] = []
                loop_uvs: list[Vec2 | None] = []
                for co_id in co_ring:
                    corec = model.records[co_id]
                    e_id = _find_ref_by_type(model, corec, "edge")
                    if e_id is None:
                        continue
                    e_vids = _discretize_edge(e_id)
                    if not e_vids:
                        continue
                    if len(e_vids) == 1:
                        if not loop_vids or loop_vids[-1] != e_vids[0]:
                            loop_vids.append(e_vids[0])
                            loop_uvs.append(None)
                        continue
                    co_fwd = _sense_is_forward(corec, True)
                    seq = list(e_vids) if co_fwd else list(reversed(e_vids))

                    # Optional exact 2D pcurve UV sampling along the coedge (verified per-coedge against 3D surface if spline)
                    pc_ref = _find_ref_by_type(model, corec, "pcurve")
                    pc = parse_acis_pcurve(model.records[pc_ref].tokens, subtype_table) if pc_ref is not None else None
                    n_pts = len(seq)
                    if pc is not None and n_pts >= 2:
                        seq_uvs_fwd: list[Vec2 | None] = [
                            eval_bspline_pcurve(pc, pc.u_min + (pc.u_max - pc.u_min) * (k / (n_pts - 1)))
                            for k in range(n_pts)
                        ]
                        seq_uvs = seq_uvs_fwd
                        # If parent face is a spline-surface, check whether pcurve direction matches seq[k] or reversed(seq_uvs_fwd)
                        f_sref = next(
                            (
                                r
                                for r in _payload_refs(frec)
                                if r >= 0 and r in model.records and model.records[r].entity_type == "spline-surface"
                            ),
                            None,
                        )
                        if f_sref is not None:
                            fbss = parse_acis_bspline_surface(model.records[f_sref].tokens, subtype_table)
                            if fbss is not None:
                                chk_idxs = sorted({0, n_pts // 4, n_pts // 2, (3 * n_pts) // 4, n_pts - 1})
                                seq_uvs_rev = list(reversed(seq_uvs_fwd))
                                err_f = sum(
                                    _v_len(
                                        _v_sub(
                                            eval_bspline_surface(fbss, seq_uvs_fwd[ci][0], seq_uvs_fwd[ci][1]),
                                            local_verts[seq[ci]],
                                        )
                                    )  # type: ignore[index]
                                    for ci in chk_idxs
                                )
                                err_r = sum(
                                    _v_len(
                                        _v_sub(
                                            eval_bspline_surface(fbss, seq_uvs_rev[ci][0], seq_uvs_rev[ci][1]),
                                            local_verts[seq[ci]],
                                        )
                                    )  # type: ignore[index]
                                    for ci in chk_idxs
                                )
                                if err_r + 1e-6 < err_f:
                                    seq_uvs = seq_uvs_rev
                    else:
                        seq_uvs = [None] * n_pts

                    if not loop_vids:
                        loop_vids.extend(seq)
                        loop_uvs.extend(seq_uvs)
                    else:
                        same_uv_start = (
                            loop_uvs[-1] is None
                            or seq_uvs[0] is None
                            or math.hypot(loop_uvs[-1][0] - seq_uvs[0][0], loop_uvs[-1][1] - seq_uvs[0][1]) < 1e-3
                        )
                        same_uv_end = (
                            loop_uvs[-1] is None
                            or seq_uvs[-1] is None
                            or math.hypot(loop_uvs[-1][0] - seq_uvs[-1][0], loop_uvs[-1][1] - seq_uvs[-1][1]) < 1e-3
                        )
                        if loop_vids[-1] == seq[0] and same_uv_start:
                            loop_vids.extend(seq[1:])
                            loop_uvs.extend(seq_uvs[1:])
                        elif loop_vids[-1] == seq[-1] and same_uv_end:
                            loop_vids.extend(list(reversed(seq))[1:])
                            loop_uvs.extend(list(reversed(seq_uvs))[1:])
                        else:
                            loop_vids.extend(seq)
                            loop_uvs.extend(seq_uvs)
                if len(loop_vids) >= 2 and loop_vids[0] == loop_vids[-1]:
                    same_uv_close = (
                        loop_uvs[0] is None
                        or loop_uvs[-1] is None
                        or math.hypot(loop_uvs[0][0] - loop_uvs[-1][0], loop_uvs[0][1] - loop_uvs[-1][1]) < 1e-3
                    )
                    if same_uv_close:
                        loop_vids.pop()
                        loop_uvs.pop()
                if len(loop_vids) >= 3:
                    loops_out.append(loop_vids)
                    loops_uv_out.append(loop_uvs)
                elif len(loop_vids) == 1:
                    apex_vids.append(loop_vids[0])
            return loops_out, loops_uv_out, apex_vids

        def _emit_tri(v0: int, v1: int, v2: int, expected_n: Vec3) -> None:
            if len({v0, v1, v2}) < 3:
                return
            tn = _tri_normal(local_verts[v0], local_verts[v1], local_verts[v2])
            if _v_dot(tn, expected_n) < 0.0:
                local_faces.append((v0, v2, v1))
            else:
                local_faces.append((v0, v1, v2))

        def _emit_oriented(items: list[tuple[int, int, int, Vec3]]) -> None:
            """Emit the triangles of one smooth face with a consistent winding.

            The expected normal of a triangle is the surface normal at the centroid of its (u, v) nodes. Near the
            apex of a cone or across the seam of a periodic surface that centroid can lie on the opposite side of the
            surface, and the triangle is wound inward. So the winding is propagated over shared edges from the
            triangle whose own normal agrees best with the surface, and a connected patch is flipped as a whole when
            the surface normals say, on balance, that it faces inward.
            """
            tris = [(a, b, c) for a, b, c, _n in items if len({a, b, c}) == 3]
            exp = [n for a, b, c, n in items if len({a, b, c}) == 3]
            if not tris:
                return
            agree = [
                _v_dot(_tri_normal(local_verts[a], local_verts[b], local_verts[c]), n)
                for (a, b, c), n in zip(tris, exp)
            ]
            e2t: dict[tuple[int, int], list[int]] = {}
            for i, (a, b, c) in enumerate(tris):
                for p, q in ((a, b), (b, c), (c, a)):
                    e2t.setdefault((p, q) if p < q else (q, p), []).append(i)
            state = [0] * len(tris)  # +1: keep the listed order, -1: reverse it
            comps: list[list[int]] = []
            for seed in sorted(range(len(tris)), key=lambda i: -abs(agree[i])):
                if state[seed]:
                    continue
                state[seed] = 1 if agree[seed] >= 0.0 else -1
                comp = [seed]
                stack = [seed]
                while stack:
                    t0 = stack.pop()
                    a, b, c = tris[t0]
                    if state[t0] < 0:
                        b, c = c, b
                    for p, q in ((a, b), (b, c), (c, a)):  # directed edges of t0 as emitted
                        nb = e2t[(p, q) if p < q else (q, p)]
                        if len(nb) != 2:
                            continue
                        u = nb[0] if nb[1] == t0 else nb[1]
                        if state[u]:
                            continue
                        ua, ub, uc = tris[u]
                        # u must run along this edge the other way round (q -> p)
                        state[u] = 1 if (q, p) in ((ua, ub), (ub, uc), (uc, ua)) else -1
                        comp.append(u)
                        stack.append(u)
                comps.append(comp)
            for comp in comps:
                flip = -1 if sum(state[i] * agree[i] for i in comp) < 0.0 else 1
                for i in comp:
                    a, b, c = tris[i]
                    local_faces.append((a, c, b) if state[i] * flip < 0 else (a, b, c))

        _face_marks: list[tuple[int, int]] = []  # (face id, index of its first triangle)
        for fid in face_ids:
            _face_marks.append((fid, len(local_faces)))
            frec = model.records[fid]
            if _face_is_double_sided(frec):
                saw_double_sided = True
            else:
                saw_single_sided = True

            surf_id = None
            for r in _payload_refs(frec):
                if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-surface"):
                    surf_id = r
                    break
            if surf_id is None:
                warnings.append(f"Face ${fid} has no surface record; skipped.")
                continue

            s_rec = model.records[surf_id]
            stype = s_rec.entity_type
            f_fwd = _sense_is_forward(frec, True)
            loops, loops_uv, apex_vids = _extract_face_loops_with_uv(fid)

            if stype == "plane-surface":
                if not loops:
                    continue
                nums = _payload_floats_and_vecs(s_rec)
                if len(nums) < 6:
                    warnings.append(f"Plane surface ${surf_id} missing root/normal; skipped.")
                    continue
                root = (nums[0], nums[1], nums[2])
                n_raw = _v_norm((nums[3], nums[4], nums[5]))
                n_eff = n_raw if f_fwd else _v_scale(n_raw, -1.0)
                u_hat, v_hat, _ = _plane_basis(n_eff)

                uv_map: dict[int, Vec2] = {}
                for lp in loops:
                    for vid in lp:
                        if vid not in uv_map:
                            rel = _v_sub(local_verts[vid], root)
                            uv_map[vid] = (_v_dot(rel, u_hat), _v_dot(rel, v_hat))

                outer_idx = max(range(len(loops)), key=lambda i: abs(_signed_area_2d([uv_map[v] for v in loops[i]])))
                outer = loops[outer_idx]
                holes = [loops[i] for i in range(len(loops)) if i != outer_idx]
                tris = _cdt_loops_2d(outer, holes, uv_map)
                if tris is None:
                    combined = _bridge_holes_2d(outer, holes, uv_map) if holes else outer
                    tris = _ear_clip_2d(combined, uv_map)
                for a, b, c in tris:
                    _emit_tri(a, b, c, n_eff)

            elif stype == "cone-surface":
                nums = _payload_floats_and_vecs(s_rec)
                if len(nums) < 12:
                    warnings.append(f"Cone surface ${surf_id} missing parameters; skipped.")
                    continue
                root = (nums[0], nums[1], nums[2])
                axis = _v_norm((nums[3], nums[4], nums[5]))
                major_vec = (nums[6], nums[7], nums[8])
                ratio = float(nums[9]) if abs(nums[9]) > 1e-12 else 1.0
                sin_a = float(nums[10])
                cos_a = float(nums[11])

                maj_len = _v_len(major_vec)
                if maj_len > 1e-12:
                    u_ax = _v_scale(major_vec, 1.0 / maj_len)
                    v_ax = _v_norm(_v_cross(axis, u_ax))
                else:
                    u_ax, v_ax, _ = _plane_basis(axis)

                def _ring_sorted(
                    ring_vids: list[int],
                    _root: Vec3 = root,
                    _axis: Vec3 = axis,
                    _u_ax: Vec3 = u_ax,
                    _v_ax: Vec3 = v_ax,
                    _ratio: float = ratio,
                ) -> tuple[float, list[int]]:
                    z_avg = sum(_v_dot(_v_sub(local_verts[v], _root), _axis) for v in ring_vids) / len(ring_vids)
                    ordered = sorted(
                        ring_vids,
                        key=lambda v: math.atan2(
                            _v_dot(_v_sub(local_verts[v], _root), _v_ax) / _ratio,
                            _v_dot(_v_sub(local_verts[v], _root), _u_ax),
                        ),
                    )
                    return z_avg, ordered

                def _cone_expected_n(
                    p_mid: Vec3,
                    _root: Vec3 = root,
                    _axis: Vec3 = axis,
                    _u_ax: Vec3 = u_ax,
                    _v_ax: Vec3 = v_ax,
                    _ratio: float = ratio,
                    _cos_a: float = cos_a,
                    _sin_a: float = sin_a,
                    _f_fwd: bool = f_fwd,
                ) -> Vec3:
                    rel = _v_sub(p_mid, _root)
                    axial = _v_scale(_axis, _v_dot(rel, _axis))
                    rad_vec = _v_sub(rel, axial)
                    if abs(_ratio - 1.0) > 1e-6:
                        cx = _v_dot(rad_vec, _u_ax)
                        cy = _v_dot(rad_vec, _v_ax)
                        radial = _v_norm(_v_add(_v_scale(_u_ax, cx), _v_scale(_v_ax, cy / (_ratio * _ratio))))
                    else:
                        radial = _v_norm(rad_vec)
                    n_out = _v_sub(_v_scale(radial, _cos_a), _v_scale(_axis, _sin_a))
                    return n_out if _f_fwd else _v_scale(n_out, -1.0)

                # winding of each loop around the axis: +-2*pi for a ring, 0 for a patch outline / hole
                def _cone_th(
                    _vid: int, _root: Vec3 = root, _u: Vec3 = u_ax, _v: Vec3 = v_ax, _rt: float = ratio
                ) -> float:
                    _rel = _v_sub(local_verts[_vid], _root)
                    return math.atan2(_v_dot(_rel, _v) / _rt, _v_dot(_rel, _u))

                def _cone_z(_vid: int, _root: Vec3 = root, _axis: Vec3 = axis) -> float:
                    return _v_dot(_v_sub(local_verts[_vid], _root), _axis)

                _wind = []
                for _lp in loops:
                    _ths = [_cone_th(v) for v in _lp]
                    _wind.append(sum(_wrap_pi(_ths[(i + 1) % len(_ths)] - _ths[i]) for i in range(len(_ths))))
                _is_ring = [abs(w) > math.pi for w in _wind]

                def _cone_refine(
                    _tris: list,
                    _uvm: dict,
                    _loops: list,
                    root: Vec3 = root,
                    axis: Vec3 = axis,
                    u_ax: Vec3 = u_ax,
                    v_ax: Vec3 = v_ax,
                    ratio: float = ratio,
                    sin_a: float = sin_a,
                ) -> list:
                    """Refine boundary-only triangles onto the cylinder / cone (radius fitted from the boundary)."""
                    _vs = [v for lp_ in _loops for v in lp_]
                    _zz = [_uvm[v][1] for v in _vs]
                    _rr = []
                    for v in _vs:
                        _rel = _v_sub(local_verts[v], root)
                        _rr.append(math.hypot(_v_dot(_rel, u_ax), _v_dot(_rel, v_ax) / ratio))
                    _zm = sum(_zz) / len(_zz)
                    _rm = sum(_rr) / len(_rr)
                    _szz = sum((z - _zm) ** 2 for z in _zz)
                    _k = (
                        sum((z - _zm) * (r - _rm) for z, r in zip(_zz, _rr)) / _szz
                        if abs(sin_a) > 1e-12 and _szz > 1e-18
                        else 0.0
                    )

                    def _ev(
                        _th: float,
                        _z: float,
                        _rm: float = _rm,
                        _k: float = _k,
                        _zm: float = _zm,
                        root: Vec3 = root,
                        axis: Vec3 = axis,
                        u_ax: Vec3 = u_ax,
                        v_ax: Vec3 = v_ax,
                        ratio: float = ratio,
                    ) -> Vec3:
                        _r = _rm + _k * (_z - _zm)
                        return _v_add(
                            _v_add(root, _v_scale(axis, _z)),
                            _v_add(_v_scale(u_ax, _r * math.cos(_th)), _v_scale(v_ax, _r * ratio * math.sin(_th))),
                        )

                    _pos = {v: local_verts[v] for v in _vs}
                    _locked = set()
                    for lp_ in _loops:
                        for _i in range(len(lp_)):
                            _a, _b = lp_[_i], lp_[(_i + 1) % len(lp_)]
                            _locked.add((_a, _b) if _a < _b else (_b, _a))
                    _xs = list(_pos.values())
                    _diag = _v_len(
                        (
                            max(p[0] for p in _xs) - min(p[0] for p in _xs),
                            max(p[1] for p in _xs) - min(p[1] for p in _xs),
                            max(p[2] for p in _xs) - min(p[2] for p in _xs),
                        )
                    )
                    return _refine_sag(
                        _tris, _uvm, _pos, _locked, _ev, lambda _pt, _uv: _alloc_vert(_pt), max(_SAG_REL * _diag, 1e-12)
                    )

                _done_cone = False
                _all_v = [v for _lp in loops for v in _lp]
                if (
                    len(loops) >= 2
                    and not apex_vids
                    and not any(_is_ring)
                    and len(set(_all_v)) == len(_all_v)
                    and _SAG_REL > 0.0
                ):
                    # Patch with holes (e.g. a hole drilled through a cylinder wall): unwrap to (theta, z).
                    _uvm: dict[int, Vec2] = {}
                    _spans = []
                    for _lp in loops:
                        _prev = None
                        _lo, _hi = 1e300, -1e300
                        for v in _lp:
                            _raw = _cone_th(v)
                            _t = _raw if _prev is None else _prev + _wrap_pi(_raw - _prev)
                            _prev = _t
                            _uvm[v] = (_t, _cone_z(v))
                            _lo, _hi = min(_lo, _t), max(_hi, _t)
                        _spans.append((_lo, _hi))
                    _oi = max(range(len(loops)), key=lambda i: abs(_signed_area_2d([_uvm[v] for v in loops[i]])))
                    _oc = 0.5 * (_spans[_oi][0] + _spans[_oi][1])
                    for _i, _lp in enumerate(loops):
                        if _i == _oi:
                            continue
                        _c = 0.5 * (_spans[_i][0] + _spans[_i][1])
                        _sh = 2.0 * math.pi * round((_oc - _c) / (2.0 * math.pi))
                        if _sh:
                            for v in _lp:
                                _uvm[v] = (_uvm[v][0] + _sh, _uvm[v][1])
                    _t0 = _triangulate_loops_2d(loops[_oi], [loops[i] for i in range(len(loops)) if i != _oi], _uvm)
                    if _t0:
                        for _a, _b, _c2 in _cone_refine(_t0, _uvm, loops):
                            _mid = _v_scale(
                                _v_add(_v_add(local_verts[_a], local_verts[_b]), local_verts[_c2]), 1.0 / 3.0
                            )
                            _emit_tri(_a, _b, _c2, _cone_expected_n(_mid))
                        _done_cone = True
                elif (
                    len(loops) == 2
                    and not apex_vids
                    and all(_is_ring)
                    and len(loops[0]) != len(loops[1])
                    and min(len(loops[0]), len(loops[1])) >= 3
                ):
                    # Two rings with different vertex counts: walk both by angle and zip them into a strip.
                    def _ring_walk(_lp: list[int], _w: float) -> tuple[list[int], list[float]]:
                        # keep the loop order (a ring may contain straight segments along the axis), make the
                        # angle increase, start at the smallest angle, and unwrap
                        _l = list(_lp) if _w > 0 else list(reversed(_lp))
                        _k0 = min(range(len(_l)), key=lambda _j: _cone_th(_l[_j]))
                        _l = _l[_k0:] + _l[:_k0]
                        _ts = [_cone_th(_l[0])]
                        for v in _l[1:]:
                            _ts.append(_ts[-1] + _wrap_pi(_cone_th(v) - _ts[-1]))
                        _ts.append(_ts[0] + 2.0 * math.pi)
                        return _l, _ts

                    _r0, _t0s = _ring_walk(loops[0], _wind[0])
                    _r1, _t1s = _ring_walk(loops[1], _wind[1])
                    _i0 = _i1 = 0
                    _n0, _n1 = len(_r0), len(_r1)
                    while _i0 < _n0 or _i1 < _n1:
                        if _i1 >= _n1 or (_i0 < _n0 and _t0s[_i0 + 1] <= _t1s[_i1 + 1]):
                            _a, _b, _c2 = _r0[_i0 % _n0], _r0[(_i0 + 1) % _n0], _r1[_i1 % _n1]
                            _i0 += 1
                        else:
                            _a, _b, _c2 = _r0[_i0 % _n0], _r1[(_i1 + 1) % _n1], _r1[_i1 % _n1]
                            _i1 += 1
                        _mid = _v_scale(_v_add(_v_add(local_verts[_a], local_verts[_b]), local_verts[_c2]), 1.0 / 3.0)
                        _emit_tri(_a, _b, _c2, _cone_expected_n(_mid))
                    _done_cone = True

                if _done_cone:
                    pass
                elif len(loops) == 1 and len(apex_vids) == 1 and len(loops[0]) >= 3:
                    # Pointed cone with separate degenerate apex loop (Real AutoCAD 38C / 9D)
                    apex_v = apex_vids[0]
                    _, base_sorted = _ring_sorted(loops[0])
                    for k in range(len(base_sorted)):
                        kn = (k + 1) % len(base_sorted)
                        v0, v1 = base_sorted[k], base_sorted[kn]
                        mid = _v_scale(_v_add(_v_add(local_verts[v0], local_verts[v1]), local_verts[apex_v]), 1.0 / 3.0)
                        _emit_tri(v0, v1, apex_v, _cone_expected_n(mid))
                elif len(loops) == 2 and len(loops[0]) == len(loops[1]) and len(loops[0]) >= 3:
                    z0, r0_sorted = _ring_sorted(loops[0])
                    z1, r1_sorted = _ring_sorted(loops[1])
                    if z1 < z0:
                        r0_sorted, r1_sorted = r1_sorted, r0_sorted
                    n_ring = len(r0_sorted)

                    def _ang_cone(
                        _vid: int, _root: Vec3 = root, _u: Vec3 = u_ax, _v: Vec3 = v_ax, _rt: float = ratio
                    ) -> float:
                        _rel = _v_sub(local_verts[_vid], _root)
                        return math.atan2(_v_dot(_rel, _v) / _rt, _v_dot(_rel, _u))

                    # Pair the rings by angle around the axis. Pairing them by nearest
                    # distance twists the strip when one ring is a slanted ellipse (sweep mitre).
                    _a0 = _ang_cone(r0_sorted[0])
                    shift = min(range(n_ring), key=lambda s: abs(_wrap_pi(_ang_cone(r1_sorted[s]) - _a0)))
                    r1_aligned = r1_sorted[shift:] + r1_sorted[:shift]
                    for k in range(n_ring):
                        kn = (k + 1) % n_ring
                        a0, a1 = r0_sorted[k], r0_sorted[kn]
                        b0, b1 = r1_aligned[k], r1_aligned[kn]
                        mid = _v_scale(
                            _v_add(_v_add(local_verts[a0], local_verts[a1]), _v_add(local_verts[b0], local_verts[b1])),
                            0.25,
                        )
                        exp_n = _cone_expected_n(mid)
                        _emit_tri(a0, a1, b1, exp_n)
                        _emit_tri(a0, b1, b0, exp_n)
                elif len(loops) == 1 and len(loops[0]) >= 3:
                    lp = loops[0]
                    zs = [_v_dot(_v_sub(local_verts[v], root), axis) for v in lp]
                    z_min, z_max = min(zs), max(zs)
                    tol = 1e-4 * max(1.0, z_max - z_min)
                    top_vids = [v for v, zv in zip(lp, zs) if abs(zv - z_max) <= tol]
                    bot_vids = [v for v, zv in zip(lp, zs) if abs(zv - z_min) <= tol]

                    def _on_axis(_vid: int, _root: Vec3 = root, _axis: Vec3 = axis, _r: float = maj_len) -> bool:
                        # a single highest / lowest vertex is an apex only if it lies on the axis.
                        # Otherwise it is just the top of a wavy trimming curve and the fan would be wrong.
                        _rel = _v_sub(local_verts[_vid], _root)
                        _rad = _v_sub(_rel, _v_scale(_axis, _v_dot(_rel, _axis)))
                        return _v_len(_rad) <= 1e-6 * max(1.0, _r)

                    if len(top_vids) == 1 and len(bot_vids) >= 3 and _on_axis(top_vids[0]):
                        apex_v = top_vids[0]
                        _, base_sorted = _ring_sorted(bot_vids)
                        for k in range(len(base_sorted)):
                            kn = (k + 1) % len(base_sorted)
                            v0, v1 = base_sorted[k], base_sorted[kn]
                            mid = _v_scale(
                                _v_add(_v_add(local_verts[v0], local_verts[v1]), local_verts[apex_v]), 1.0 / 3.0
                            )
                            _emit_tri(v0, v1, apex_v, _cone_expected_n(mid))
                    elif len(bot_vids) == 1 and len(top_vids) >= 3 and _on_axis(bot_vids[0]):
                        apex_v = bot_vids[0]
                        _, base_sorted = _ring_sorted(top_vids)
                        for k in range(len(base_sorted)):
                            kn = (k + 1) % len(base_sorted)
                            v0, v1 = base_sorted[k], base_sorted[kn]
                            mid = _v_scale(
                                _v_add(_v_add(local_verts[v0], local_verts[v1]), local_verts[apex_v]), 1.0 / 3.0
                            )
                            _emit_tri(v0, v1, apex_v, _cone_expected_n(mid))
                    else:
                        # General trimmed cylindrical/conical patch: unwrap continuous (theta, z) along the loop
                        uv_cyl: dict[int, Vec2] = {}
                        prev_th: float | None = None
                        for idx_v, vid in enumerate(lp):
                            rel = _v_sub(local_verts[vid], root)
                            raw_th = math.atan2(_v_dot(rel, v_ax) / ratio, _v_dot(rel, u_ax))
                            if prev_th is None:
                                th = raw_th
                            else:
                                th = prev_th + _wrap_pi(raw_th - prev_th)
                            prev_th = th
                            uv_cyl[vid] = (th, zs[idx_v])

                        if len(bot_vids) >= 2 and len(top_vids) >= 2 and len(bot_vids) + len(top_vids) == len(lp):
                            # Two-chain ruling strip along cylinder/cone generators (zero cross-arc chords)
                            bot_s = sorted(bot_vids, key=lambda v: uv_cyl[v][0])
                            top_s = sorted(top_vids, key=lambda v: uv_cyl[v][0])
                            ib, it = 0, 0
                            while ib < len(bot_s) - 1 or it < len(top_s) - 1:
                                if ib == len(bot_s) - 1:
                                    a, b, c = bot_s[ib], top_s[it + 1], top_s[it]
                                    it += 1
                                elif it == len(top_s) - 1:
                                    a, b, c = bot_s[ib], bot_s[ib + 1], top_s[it]
                                    ib += 1
                                else:
                                    th_b_next = uv_cyl[bot_s[ib + 1]][0]
                                    th_t_next = uv_cyl[top_s[it + 1]][0]
                                    if th_b_next <= th_t_next:
                                        a, b, c = bot_s[ib], bot_s[ib + 1], top_s[it]
                                        ib += 1
                                    else:
                                        a, b, c = bot_s[ib], top_s[it + 1], top_s[it]
                                        it += 1
                                mid = _v_scale(
                                    _v_add(_v_add(local_verts[a], local_verts[b]), local_verts[c]),
                                    1.0 / 3.0,
                                )
                                _emit_tri(a, b, c, _cone_expected_n(mid))
                        else:
                            tris = _ear_clip_2d(lp, uv_cyl)
                            if tris and _SAG_REL > 0.0 and len(set(lp)) == len(lp):
                                # the boundary-only triangles cut straight through the cylinder / cone.
                                # Refine them onto the surface. Radius as a linear function of height is fitted
                                # from the boundary points, so no sign convention of the cone angle is needed.
                                _rr = []
                                for _vid in lp:
                                    _rel = _v_sub(local_verts[_vid], root)
                                    _rr.append(math.hypot(_v_dot(_rel, u_ax), _v_dot(_rel, v_ax) / ratio))
                                _zm = sum(zs) / len(zs)
                                _rm = sum(_rr) / len(_rr)
                                _szz = sum((z - _zm) ** 2 for z in zs)
                                _k = (
                                    sum((z - _zm) * (r - _rm) for z, r in zip(zs, _rr)) / _szz
                                    if abs(sin_a) > 1e-12 and _szz > 1e-18
                                    else 0.0
                                )

                                def _ev_cone(
                                    _th: float,
                                    _z: float,
                                    _root: Vec3 = root,
                                    _axis: Vec3 = axis,
                                    _u: Vec3 = u_ax,
                                    _v: Vec3 = v_ax,
                                    _ratio: float = ratio,
                                    _r0: float = _rm,
                                    _z0: float = _zm,
                                    _kk: float = _k,
                                ) -> Vec3:
                                    _r = _r0 + _kk * (_z - _z0)
                                    return _v_add(
                                        _v_add(_root, _v_scale(_axis, _z)),
                                        _v_add(
                                            _v_scale(_u, _r * math.cos(_th)), _v_scale(_v, _r * _ratio * math.sin(_th))
                                        ),
                                    )

                                _pos = {v: local_verts[v] for v in lp}
                                _locked = set()
                                for _i in range(len(lp)):
                                    _a, _b = lp[_i], lp[(_i + 1) % len(lp)]
                                    _locked.add((_a, _b) if _a < _b else (_b, _a))
                                _xs = list(_pos.values())
                                _diag = _v_len(
                                    (
                                        max(p[0] for p in _xs) - min(p[0] for p in _xs),
                                        max(p[1] for p in _xs) - min(p[1] for p in _xs),
                                        max(p[2] for p in _xs) - min(p[2] for p in _xs),
                                    )
                                )
                                tris = _refine_sag(
                                    tris,
                                    uv_cyl,
                                    _pos,
                                    _locked,
                                    _ev_cone,
                                    lambda _pt, _uv: _alloc_vert(_pt),
                                    max(_SAG_REL * _diag, 1e-12),
                                )
                            if tris:
                                for a, b, c in tris:
                                    mid = _v_scale(
                                        _v_add(_v_add(local_verts[a], local_verts[b]), local_verts[c]),
                                        1.0 / 3.0,
                                    )
                                    _emit_tri(a, b, c, _cone_expected_n(mid))
                            else:
                                warnings.append(f"Unsupported single-loop cone topology on face ${fid}.")
                else:
                    warnings.append(f"Unsupported multi-loop cone topology ({len(loops)} loops) on face ${fid}.")

            elif stype == "sphere-surface":
                nums = _payload_floats_and_vecs(s_rec)
                if len(nums) < 4:
                    warnings.append(f"Sphere surface ${surf_id} missing center/radius; skipped.")
                    continue
                center = (nums[0], nums[1], nums[2])
                rad = abs(float(nums[3]))
                sign = 1.0 if f_fwd else -1.0
                if (
                    loops
                    and _SAG_REL > 0.0
                    and len({v for lp_ in loops for v in lp_}) == sum(len(lp_) for lp_ in loops)
                ):
                    # Trimmed sphere face by stereographic projection. Unwrapping the loops in (longitude, latitude)
                    # about the z axis breaks when the face contains a pole or its boundary circles the axis (a
                    # sphere sliced by a plane gave a 95 % wrong volume).
                    # The side of the boundary the face lies on comes from the loop direction (face on the left).
                    _ax = _ay = _az = 0.0
                    for lp_ in loops:
                        for _i in range(len(lp_)):
                            _p = _v_sub(local_verts[lp_[_i]], center)
                            _q = _v_sub(local_verts[lp_[(_i + 1) % len(lp_)]], center)
                            _c = _v_cross(_p, _q)
                            _ax += _c[0]
                            _ay += _c[1]
                            _az += _c[2]
                    _d = _v_norm(_v_scale((_ax, _ay, _az), sign))
                    if _v_len(_d) > 0.5:
                        _su, _sv, _ = _plane_basis(_d)

                        def _st_fwd(
                            _pt: Vec3, _d: Vec3 = _d, _su: Vec3 = _su, _sv: Vec3 = _sv, center: Vec3 = center
                        ) -> Vec2:
                            _r = _v_sub(_pt, center)
                            _l = max(_v_len(_r), 1e-300)
                            _den = 1.0 + _v_dot(_r, _d) / _l
                            if _den < 1e-9:
                                raise ValueError("boundary passes through the projection pole")
                            return (_v_dot(_r, _su) / _l / _den, _v_dot(_r, _sv) / _l / _den)

                        def _st_inv(
                            _x: float,
                            _y: float,
                            _d: Vec3 = _d,
                            _su: Vec3 = _su,
                            _sv: Vec3 = _sv,
                            center: Vec3 = center,
                            rad: float = rad,
                        ) -> Vec3:
                            _s2 = _x * _x + _y * _y
                            _k = rad / (1.0 + _s2)
                            return _v_add(
                                center,
                                _v_add(
                                    _v_add(_v_scale(_su, 2.0 * _x * _k), _v_scale(_sv, 2.0 * _y * _k)),
                                    _v_scale(_d, (1.0 - _s2) * _k),
                                ),
                            )

                        try:
                            _uvm = {v: _st_fwd(local_verts[v]) for lp_ in loops for v in lp_}
                            _oi = max(
                                range(len(loops)), key=lambda i: abs(_signed_area_2d([_uvm[v] for v in loops[i]]))
                            )
                            _t0 = _triangulate_loops_2d(
                                loops[_oi], [loops[i] for i in range(len(loops)) if i != _oi], _uvm
                            )
                        except ValueError:
                            _t0 = None
                        if _t0:
                            _pos = {v: local_verts[v] for lp_ in loops for v in lp_}
                            _locked = set()
                            for lp_ in loops:
                                for _i in range(len(lp_)):
                                    _a, _b = lp_[_i], lp_[(_i + 1) % len(lp_)]
                                    _locked.add((_a, _b) if _a < _b else (_b, _a))
                            _cap_items: list[tuple[int, int, int, Vec3]] = []
                            for _a, _b, _c2 in _refine_sag(
                                _t0,
                                _uvm,
                                _pos,
                                _locked,
                                _st_inv,
                                lambda _pt, _uv: _alloc_vert(_pt),
                                max(_SAG_REL * 2.0 * rad, 1e-12),
                            ):
                                _mid = _v_scale(
                                    _v_add(_v_add(local_verts[_a], local_verts[_b]), local_verts[_c2]), 1.0 / 3.0
                                )
                                _cap_items.append((_a, _b, _c2, _v_scale(_v_sub(_mid, center), sign)))
                            _emit_oriented(_cap_items)
                            continue
                if loops:
                    # Single planar circular cut loop on a sphere: stitch exact boundary loop rings up to cap apex
                    if len(loops) == 1 and len(loops[0]) >= 3:
                        lp0 = loops[0]
                        n_lp0 = len(lp0)
                        nx = ny = nz = 0.0
                        for i in range(n_lp0):
                            pa = local_verts[lp0[i]]
                            pb = local_verts[lp0[(i + 1) % n_lp0]]
                            nx += (pa[1] - pb[1]) * (pa[2] + pb[2])
                            ny += (pa[2] - pb[2]) * (pa[0] + pb[0])
                            nz += (pa[0] - pb[0]) * (pa[1] + pb[1])
                        n_len = _v_len((nx, ny, nz))
                        if n_len > 1e-12:
                            n_cut = (nx / n_len, ny / n_len, nz / n_len)
                            hs = [_v_dot(_v_sub(local_verts[v], center), n_cut) for v in lp0]
                            h_mean = sum(hs) / n_lp0
                            planar_tol = max(1e-3 * rad, 1e-5)
                            if max(abs(h - h_mean) for h in hs) <= planar_tol:
                                vote = 0.0
                                for i in range(n_lp0):
                                    pa = local_verts[lp0[i]]
                                    pb = local_verts[lp0[(i + 1) % n_lp0]]
                                    seg_d = _v_sub(pb, pa)
                                    if _v_len(seg_d) <= 1e-12:
                                        continue
                                    mid = _v_scale(_v_add(pa, pb), 0.5)
                                    out_n = _v_scale(_v_norm(_v_sub(mid, center)), sign)
                                    vote += _v_dot(_v_cross(out_n, _v_norm(seg_d)), n_cut)
                                pole_dir = n_cut if vote >= 0.0 else _v_scale(n_cut, -1.0)
                                h_signed = _v_dot(_v_sub(local_verts[lp0[0]], center), pole_dir)
                                u_cap, v_cap, _ = _plane_basis(pole_dir)
                                phi_cut = math.asin(max(-1.0, min(1.0, h_signed / max(rad, 1e-12))))
                                sweep = 0.5 * math.pi - phi_cut
                                if sweep > 1e-6:
                                    n_rings = max(4, round((angular_segments / 2.0) * (sweep / math.pi)))
                                    thetas = [
                                        math.atan2(
                                            _v_dot(_v_sub(local_verts[v], center), v_cap),
                                            _v_dot(_v_sub(local_verts[v], center), u_cap),
                                        )
                                        for v in lp0
                                    ]
                                    ring_prev = list(lp0)
                                    for ir in range(1, n_rings):
                                        phi = phi_cut + sweep * (ir / float(n_rings))
                                        r_xy = rad * math.cos(phi)
                                        z_c = rad * math.sin(phi)
                                        ring_curr: list[int] = []
                                        for th in thetas:
                                            radial = _v_add(
                                                _v_scale(u_cap, r_xy * math.cos(th)),
                                                _v_scale(v_cap, r_xy * math.sin(th)),
                                            )
                                            ring_curr.append(
                                                _alloc_vert(_v_add(center, _v_add(radial, _v_scale(pole_dir, z_c))))
                                            )
                                        for i in range(n_lp0):
                                            inext = (i + 1) % n_lp0
                                            a0, a1 = ring_prev[i], ring_prev[inext]
                                            b0, b1 = ring_curr[i], ring_curr[inext]
                                            mid = _v_scale(
                                                _v_add(
                                                    _v_add(local_verts[a0], local_verts[a1]),
                                                    _v_add(local_verts[b0], local_verts[b1]),
                                                ),
                                                0.25,
                                            )
                                            exp_n = _v_scale(_v_sub(mid, center), sign)
                                            _emit_tri(a0, a1, b1, exp_n)
                                            _emit_tri(a0, b1, b0, exp_n)
                                        ring_prev = ring_curr
                                    apex_vid = _alloc_vert(_v_add(center, _v_scale(pole_dir, rad)))
                                    for i in range(n_lp0):
                                        inext = (i + 1) % n_lp0
                                        a0, a1 = ring_prev[i], ring_prev[inext]
                                        mid = _v_scale(
                                            _v_add(_v_add(local_verts[a0], local_verts[a1]), local_verts[apex_vid]),
                                            1.0 / 3.0,
                                        )
                                        _emit_tri(a0, a1, apex_vid, _v_scale(_v_sub(mid, center), sign))
                                    continue

                    # Trimmed sphere-surface: unwrap loops in spherical (theta, phi) + interior curved refinement
                    node_to_vid: dict[int, int] = {}
                    uv_nodes: dict[int, Vec2] = {}
                    node_loops: list[list[int]] = []
                    nid = 0
                    for lp in loops:
                        n_lp: list[int] = []
                        prev_th: float | None = None
                        for vid in lp:
                            rel = _v_sub(local_verts[vid], center)
                            r_len = max(_v_len(rel), 1e-12)
                            phi = math.asin(max(-1.0, min(1.0, rel[2] / r_len)))
                            raw_th = math.atan2(rel[1], rel[0])
                            th = raw_th if prev_th is None else (prev_th + _wrap_pi(raw_th - prev_th))
                            prev_th = th
                            node_to_vid[nid] = vid
                            uv_nodes[nid] = (th, phi)
                            n_lp.append(nid)
                            nid += 1
                        node_loops.append(n_lp)

                    outer_idx = max(
                        range(len(node_loops)), key=lambda i: abs(_signed_area_2d([uv_nodes[v] for v in node_loops[i]]))
                    )
                    outer_n = node_loops[outer_idx]
                    holes_n = [node_loops[i] for i in range(len(node_loops)) if i != outer_idx]
                    combined_n = _bridge_holes_2d(outer_n, holes_n, uv_nodes) if holes_n else outer_n
                    base_tris = _ear_clip_2d(combined_n, uv_nodes)

                    # Insert interior spherical grid points to capture curvature accurately
                    us_all = [p[0] for p in uv_nodes.values()]
                    vs_all = [p[1] for p in uv_nodes.values()]
                    th0, th1 = min(us_all), max(us_all)
                    ph0, ph1 = min(vs_all), max(vs_all)
                    nu_s = max(4, min(12, round(angular_segments * abs(th1 - th0) / (2.0 * math.pi))))
                    nv_s = max(4, min(10, round((angular_segments // 2) * abs(ph1 - ph0) / math.pi)))
                    candidates: list[tuple[int, Vec2]] = []
                    for iv in range(1, nv_s):
                        ph = ph0 + (ph1 - ph0) * (iv / nv_s)
                        for iu in range(1, nu_s):
                            th = th0 + (th1 - th0) * (iu / nu_s)
                            candidates.append((nid, (th, ph)))
                            nid += 1
                    refined = refine_uv_triangulation(
                        base_tris, uv_nodes, node_loops, candidates, min_boundary_dist=0.04
                    )
                    for a, b, c in refined:
                        for nd in (a, b, c):
                            if nd not in node_to_vid:
                                th, ph = uv_nodes[nd]
                                pt3 = _v_add(
                                    center,
                                    (
                                        rad * math.cos(ph) * math.cos(th),
                                        rad * math.cos(ph) * math.sin(th),
                                        rad * math.sin(ph),
                                    ),
                                )
                                node_to_vid[nd] = _alloc_vert(pt3)
                        v0, v1, v2 = node_to_vid[a], node_to_vid[b], node_to_vid[c]
                        mid = _v_scale(_v_add(_v_add(local_verts[v0], local_verts[v1]), local_verts[v2]), 1.0 / 3.0)
                        _emit_tri(v0, v1, v2, _v_scale(_v_sub(mid, center), sign))
                    continue
                n_lon = max(16, angular_segments)
                n_lat = max(8, angular_segments // 2)
                pole_s = _alloc_vert(_v_add(center, (0.0, 0.0, -rad)))
                pole_n = _alloc_vert(_v_add(center, (0.0, 0.0, rad)))
                rings: list[list[int]] = []
                for ilat in range(1, n_lat):
                    phi = -0.5 * math.pi + math.pi * (ilat / n_lat)
                    z = rad * math.sin(phi)
                    r_xy = rad * math.cos(phi)
                    row: list[int] = []
                    for ilon in range(n_lon):
                        th = 2.0 * math.pi * (ilon / n_lon)
                        row.append(_alloc_vert(_v_add(center, (r_xy * math.cos(th), r_xy * math.sin(th), z))))
                    rings.append(row)

                for ilon in range(n_lon):
                    ilon_n = (ilon + 1) % n_lon
                    v0, v1 = rings[0][ilon], rings[0][ilon_n]
                    mid = _v_scale(_v_add(_v_add(local_verts[pole_s], local_verts[v0]), local_verts[v1]), 1.0 / 3.0)
                    _emit_tri(pole_s, v1, v0, _v_scale(_v_sub(mid, center), sign))

                for r_idx in range(len(rings) - 1):
                    r_lo, r_hi = rings[r_idx], rings[r_idx + 1]
                    for ilon in range(n_lon):
                        ilon_n = (ilon + 1) % n_lon
                        a0, a1 = r_lo[ilon], r_lo[ilon_n]
                        b0, b1 = r_hi[ilon], r_hi[ilon_n]
                        mid = _v_scale(
                            _v_add(_v_add(local_verts[a0], local_verts[a1]), _v_add(local_verts[b0], local_verts[b1])),
                            0.25,
                        )
                        exp_n = _v_scale(_v_sub(mid, center), sign)
                        _emit_tri(a0, a1, b1, exp_n)
                        _emit_tri(a0, b1, b0, exp_n)

                top_ring = rings[-1]
                for ilon in range(n_lon):
                    ilon_n = (ilon + 1) % n_lon
                    v0, v1 = top_ring[ilon], top_ring[ilon_n]
                    mid = _v_scale(_v_add(_v_add(local_verts[pole_n], local_verts[v0]), local_verts[v1]), 1.0 / 3.0)
                    _emit_tri(pole_n, v0, v1, _v_scale(_v_sub(mid, center), sign))

            elif stype == "torus-surface":
                nums = _payload_floats_and_vecs(s_rec)
                if len(nums) < 8:
                    warnings.append(f"Torus surface ${surf_id} missing parameters; skipped.")
                    continue
                center = (nums[0], nums[1], nums[2])
                normal = _v_norm((nums[3], nums[4], nums[5]))
                r_maj = abs(float(nums[6]))
                r_min = abs(float(nums[7]))
                u_ax, v_ax, n_ax = _plane_basis(normal)
                sign = 1.0 if f_fwd else -1.0

                if len(loops) == 2 and len(loops[0]) == len(loops[1]) and len(loops[0]) >= 3:
                    # Two-ring trimmed toroidal elbow / pipe sweep (e.g., ezdxf_3dsolids.dxf handle A6)
                    def _torus_ring_info(
                        ring_vids: list[int],
                        _center: Vec3 = center,
                        _u_ax: Vec3 = u_ax,
                        _v_ax: Vec3 = v_ax,
                        _n_ax: Vec3 = n_ax,
                    ) -> tuple[float, list[int], list[float]]:
                        n_r = len(ring_vids)
                        rc = (
                            sum(local_verts[v][0] for v in ring_vids) / n_r,
                            sum(local_verts[v][1] for v in ring_vids) / n_r,
                            sum(local_verts[v][2] for v in ring_vids) / n_r,
                        )
                        rel_c = _v_sub(rc, _center)
                        u_ang = math.atan2(_v_dot(rel_c, _v_ax), _v_dot(rel_c, _u_ax))
                        rad_dir = _v_add(_v_scale(_u_ax, math.cos(u_ang)), _v_scale(_v_ax, math.sin(u_ang)))
                        phis = [
                            math.atan2(
                                _v_dot(_v_sub(local_verts[v], rc), _n_ax), _v_dot(_v_sub(local_verts[v], rc), rad_dir)
                            )
                            for v in ring_vids
                        ]
                        order = sorted(range(n_r), key=lambda idx: phis[idx])
                        return u_ang, [ring_vids[i] for i in order], [phis[i] for i in order]

                    u0, r0_vids, r0_phis = _torus_ring_info(loops[0])
                    u1, r1_vids, r1_phis = _torus_ring_info(loops[1])
                    n_pol = len(r0_vids)

                    # Align ring 1 poloidal angles to ring 0 by minimum angular error
                    best_shift = min(
                        range(n_pol),
                        key=lambda s: sum(abs(_wrap_pi(r1_phis[(k + s) % n_pol] - r0_phis[k])) for k in range(n_pol)),
                    )
                    r1_vids = r1_vids[best_shift:] + r1_vids[:best_shift]
                    r1_phis = r1_phis[best_shift:] + r1_phis[:best_shift]

                    # Shortest angular sweep between u0 and u1 (verified against loop interior)
                    du = _wrap_pi(u1 - u0)
                    if abs(du) < 1e-6:
                        du = 2.0 * math.pi
                    n_sweep = max(4, round(angular_segments * abs(du) / (2.0 * math.pi)))

                    sweep_rings: list[list[int]] = [r0_vids]
                    for step in range(1, n_sweep):
                        frac = step / n_sweep
                        u_cur = u0 + du * frac
                        rad_dir = _v_add(_v_scale(u_ax, math.cos(u_cur)), _v_scale(v_ax, math.sin(u_cur)))
                        ring_c = _v_add(center, _v_scale(rad_dir, r_maj))
                        mid_ring: list[int] = []
                        for k in range(n_pol):
                            phi_k = r0_phis[k] + _wrap_pi(r1_phis[k] - r0_phis[k]) * frac
                            off = _v_add(
                                _v_scale(rad_dir, r_min * math.cos(phi_k)), _v_scale(n_ax, r_min * math.sin(phi_k))
                            )
                            mid_ring.append(_alloc_vert(_v_add(ring_c, off)))
                        sweep_rings.append(mid_ring)
                    sweep_rings.append(r1_vids)

                    for s_idx in range(n_sweep):
                        u_mid = u0 + du * ((s_idx + 0.5) / n_sweep)
                        rad_m = _v_add(_v_scale(u_ax, math.cos(u_mid)), _v_scale(v_ax, math.sin(u_mid)))
                        ring_cm = _v_add(center, _v_scale(rad_m, r_maj))
                        ra, rb = sweep_rings[s_idx], sweep_rings[s_idx + 1]
                        for k in range(n_pol):
                            kn = (k + 1) % n_pol
                            a0, a1 = ra[k], ra[kn]
                            b0, b1 = rb[k], rb[kn]
                            mid = _v_scale(
                                _v_add(
                                    _v_add(local_verts[a0], local_verts[a1]), _v_add(local_verts[b0], local_verts[b1])
                                ),
                                0.25,
                            )
                            exp_n = _v_scale(_v_sub(mid, ring_cm), sign)
                            _emit_tri(a0, a1, b1, exp_n)
                            _emit_tri(a0, b1, b0, exp_n)
                elif not loops:
                    # Full closed torus
                    n_maj = max(16, angular_segments)
                    n_min = max(12, angular_segments // 2)
                    grid: list[list[int]] = []
                    for imaj in range(n_maj):
                        th = 2.0 * math.pi * (imaj / n_maj)
                        rad_dir = _v_add(_v_scale(u_ax, math.cos(th)), _v_scale(v_ax, math.sin(th)))
                        ring_c = _v_add(center, _v_scale(rad_dir, r_maj))
                        row: list[int] = []
                        for imin in range(n_min):
                            ph = 2.0 * math.pi * (imin / n_min)
                            off = _v_add(_v_scale(rad_dir, r_min * math.cos(ph)), _v_scale(n_ax, r_min * math.sin(ph)))
                            row.append(_alloc_vert(_v_add(ring_c, off)))
                        grid.append(row)

                    for imaj in range(n_maj):
                        imaj_n = (imaj + 1) % n_maj
                        th_m = 2.0 * math.pi * ((imaj + 0.5) / n_maj)
                        rad_m = _v_add(_v_scale(u_ax, math.cos(th_m)), _v_scale(v_ax, math.sin(th_m)))
                        ring_cm = _v_add(center, _v_scale(rad_m, r_maj))
                        for imin in range(n_min):
                            imin_n = (imin + 1) % n_min
                            a0 = grid[imaj][imin]
                            a1 = grid[imaj_n][imin]
                            b1 = grid[imaj_n][imin_n]
                            b0 = grid[imaj][imin_n]
                            mid = _v_scale(
                                _v_add(
                                    _v_add(local_verts[a0], local_verts[a1]), _v_add(local_verts[b0], local_verts[b1])
                                ),
                                0.25,
                            )
                            exp_n = _v_scale(_v_sub(mid, ring_cm), sign)
                            _emit_tri(a0, a1, b1, exp_n)
                            _emit_tri(a0, b1, b0, exp_n)
                else:
                    warnings.append(
                        f"Unsupported trimmed torus-surface topology ({len(loops)} loops) on face ${fid}; skipped."
                    )

            elif stype == "spline-surface":
                bss = parse_acis_bspline_surface(s_rec.tokens, subtype_table)
                if bss is None:
                    warnings.append(
                        f"Unsupported surface type '{stype}' on face ${fid} (no bs3_surface block; skipped cleanly)."
                    )
                    continue
                s_fwd = _sense_is_forward(s_rec, True)
                sign = 1.0 if (f_fwd == s_fwd) else -1.0
                if not loops:
                    # Untrimmed full parametric NURBS patch
                    nu_g = max(8, angular_segments // 2) if bss.u_degree >= 2 else max(2, len(bss.u_distinct) - 1)
                    nv_g = max(8, angular_segments // 2) if bss.v_degree >= 2 else max(2, len(bss.v_distinct) - 1)
                    grid_v: list[list[int]] = []
                    for iv in range(nv_g + 1):
                        v = bss.v_min + (bss.v_max - bss.v_min) * (iv / nv_g)
                        row_v: list[int] = []
                        for iu in range(nu_g + 1):
                            u = bss.u_min + (bss.u_max - bss.u_min) * (iu / nu_g)
                            row_v.append(_alloc_vert(eval_bspline_surface(bss, u, v)))
                        grid_v.append(row_v)
                    for iv in range(nv_g):
                        vm = bss.v_min + (bss.v_max - bss.v_min) * ((iv + 0.5) / nv_g)
                        for iu in range(nu_g):
                            um = bss.u_min + (bss.u_max - bss.u_min) * ((iu + 0.5) / nu_g)
                            exp_n = _v_scale(eval_bspline_surface_normal(bss, um, vm), sign)
                            a0, a1 = grid_v[iv][iu], grid_v[iv][iu + 1]
                            b1, b0 = grid_v[iv + 1][iu + 1], grid_v[iv + 1][iu]
                            _emit_tri(a0, a1, b1, exp_n)
                            _emit_tri(a0, b1, b0, exp_n)
                    continue

                # Trimmed NURBS surface (handles arbitrary holes, periodic seams & curved interior refinement!)
                lin_ext = _detect_linear_v_extrusion(bss)
                if lin_ext is not None:
                    dv_ext, dv_len = lin_ext
                    p0_ref = bss.poles[0][0]
                    inv_dv2 = 1.0 / (dv_len * dv_len)
                    s_vals = [_v_dot(_v_sub(local_verts[vid], p0_ref), dv_ext) * inv_dv2 for lp in loops for vid in lp]
                    if s_vals and (min(s_vals) < -1e-3 or max(s_vals) > 1.0 + 1e-3):
                        # Extrapolate linear-in-v ruled/extruded spline along dv (e.g., sumsur/skinsur trimmed past [0,1])
                        base_proj = SurfaceUVProjector(bss, grid_n=13)
                        node_to_vid_e: dict[int, int] = {}
                        uv_nodes_e: dict[int, Vec2] = {}
                        node_loops_e: list[list[int]] = []
                        nid_e = 0
                        for lp in loops:
                            n_lp_e: list[int] = []
                            prev_u: float | None = None
                            for vid in lp:
                                pt = local_verts[vid]
                                s_par = _v_dot(_v_sub(pt, p0_ref), dv_ext) * inv_dv2
                                pt_base = _v_sub(pt, _v_scale(dv_ext, s_par))
                                hint_uv = (prev_u, bss.v_min) if prev_u is not None else None
                                u_par, _ = base_proj.project(pt_base, hint=hint_uv)
                                prev_u = u_par
                                node_to_vid_e[nid_e] = vid
                                uv_nodes_e[nid_e] = (u_par, s_par)
                                n_lp_e.append(nid_e)
                                nid_e += 1
                            node_loops_e.append(n_lp_e)
                        if len(node_loops_e) == 1:
                            lp0_e = node_loops_e[0]
                            s_all = [uv_nodes_e[nd][1] for nd in lp0_e]
                            s_lo, s_hi = min(s_all), max(s_all)
                            tol_s = 1e-3 * max(1.0, s_hi - s_lo)
                            c_lo = sorted(
                                [nd for nd in lp0_e if abs(uv_nodes_e[nd][1] - s_lo) <= tol_s],
                                key=lambda nd: uv_nodes_e[nd][0],
                            )
                            c_hi = sorted(
                                [nd for nd in lp0_e if abs(uv_nodes_e[nd][1] - s_hi) <= tol_s],
                                key=lambda nd: uv_nodes_e[nd][0],
                            )
                            if len(c_lo) >= 2 and len(c_hi) >= 2 and len(c_lo) + len(c_hi) == len(lp0_e):
                                ib, it = 0, 0
                                while ib < len(c_lo) - 1 or it < len(c_hi) - 1:
                                    if ib == len(c_lo) - 1:
                                        a, b, c = c_lo[ib], c_hi[it + 1], c_hi[it]
                                        it += 1
                                    elif (
                                        it == len(c_hi) - 1
                                        or uv_nodes_e[c_lo[ib + 1]][0] <= uv_nodes_e[c_hi[it + 1]][0]
                                    ):
                                        a, b, c = c_lo[ib], c_lo[ib + 1], c_hi[it]
                                        ib += 1
                                    else:
                                        a, b, c = c_lo[ib], c_hi[it + 1], c_hi[it]
                                        it += 1
                                    v0, v1, v2 = node_to_vid_e[a], node_to_vid_e[b], node_to_vid_e[c]
                                    if len({v0, v1, v2}) == 3:
                                        um = (uv_nodes_e[a][0] + uv_nodes_e[b][0] + uv_nodes_e[c][0]) / 3.0
                                        _emit_tri(
                                            v0, v1, v2, _v_scale(eval_bspline_surface_normal(bss, um, bss.v_min), sign)
                                        )
                                continue
                        outer_i = max(
                            range(len(node_loops_e)),
                            key=lambda i: abs(_signed_area_2d([uv_nodes_e[v] for v in node_loops_e[i]])),
                        )
                        outer_e = node_loops_e[outer_i]
                        holes_e = [node_loops_e[i] for i in range(len(node_loops_e)) if i != outer_i]
                        tris_e = _triangulate_loops_2d(outer_e, holes_e, uv_nodes_e) or []

                        def _extended_point(uu: float, ss: float, _bss: Any = bss, _dv: Vec3 = dv_ext) -> Vec3:
                            return _v_add(eval_bspline_surface(_bss, uu, _bss.v_min), _v_scale(_dv, ss))

                        if tris_e and _SAG_REL_SPLINE > 0.0:
                            # The boundary-only triangles cut straight across a surface that bends in u: they were
                            # 1 % too large on extruded walls, and a volume 0.1 % small. Refine them onto the extended
                            # surface like every other spline face.
                            pos_e = {nd: local_verts[node_to_vid_e[nd]] for lp_e in node_loops_e for nd in lp_e}
                            locked_e: set[tuple[int, int]] = set()
                            for lp_e in node_loops_e:
                                for i_e in range(len(lp_e)):
                                    a_e, b_e = lp_e[i_e], lp_e[(i_e + 1) % len(lp_e)]
                                    locked_e.add((a_e, b_e) if a_e < b_e else (b_e, a_e))
                            xs_e = list(pos_e.values())
                            diag_e = _v_len(
                                (
                                    max(p[0] for p in xs_e) - min(p[0] for p in xs_e),
                                    max(p[1] for p in xs_e) - min(p[1] for p in xs_e),
                                    max(p[2] for p in xs_e) - min(p[2] for p in xs_e),
                                )
                            )
                            box_e = [nid_e]

                            def _alloc_e(
                                _p: Vec3, _uv: Vec2, _box: list[int] = box_e, _n2v: dict[int, int] = node_to_vid_e
                            ) -> int:
                                _id = _box[0]
                                _box[0] += 1
                                _n2v[_id] = _alloc_vert(_p)
                                return _id

                            tris_e = _refine_sag(
                                tris_e,
                                uv_nodes_e,
                                pos_e,
                                locked_e,
                                _extended_point,
                                _alloc_e,
                                max(_SAG_REL_SPLINE * diag_e, 1e-12),
                                max(_MAX_FACE_TRIS_SPLINE, 2 * len(tris_e)),
                            )
                        ext_items: list[tuple[int, int, int, Vec3]] = []
                        for a, b, c in tris_e:
                            for nd in (a, b, c):
                                if nd not in node_to_vid_e:
                                    uu, ss = uv_nodes_e[nd]
                                    node_to_vid_e[nd] = _alloc_vert(_extended_point(uu, ss))
                            v0, v1, v2 = node_to_vid_e[a], node_to_vid_e[b], node_to_vid_e[c]
                            if len({v0, v1, v2}) == 3:
                                um = (uv_nodes_e[a][0] + uv_nodes_e[b][0] + uv_nodes_e[c][0]) / 3.0
                                ext_items.append(
                                    (v0, v1, v2, _v_scale(eval_bspline_surface_normal(bss, um, bss.v_min), sign))
                                )
                        _emit_oriented(ext_items)
                        continue

                proj = SurfaceUVProjector(bss, grid_n=13)
                u_span = max(1e-9, bss.u_max - bss.u_min)
                v_span = max(1e-9, bss.v_max - bss.v_min)
                u_closed = (
                    bss.u_form in ("periodic", "closed")
                    or _v_len(
                        _v_sub(
                            eval_bspline_surface(bss, bss.u_min, 0.5 * (bss.v_min + bss.v_max)),
                            eval_bspline_surface(bss, bss.u_max, 0.5 * (bss.v_min + bss.v_max)),
                        )
                    )
                    < 1e-4
                )
                v_closed = (
                    bss.v_form in ("periodic", "closed")
                    or _v_len(
                        _v_sub(
                            eval_bspline_surface(bss, 0.5 * (bss.u_min + bss.u_max), bss.v_min),
                            eval_bspline_surface(bss, 0.5 * (bss.u_min + bss.u_max), bss.v_max),
                        )
                    )
                    < 1e-4
                )

                node_to_vid: dict[int, int] = {}
                uv_nodes: dict[int, Vec2] = {}
                node_loops: list[list[int]] = []
                nid = 0

                # Optional per-coedge exact 2D pcurve check (verifying forward vs reversed orientation on this surface)
                for lp, lp_pc_uvs in zip(loops, loops_uv):
                    use_pcurve = len(lp_pc_uvs) == len(lp) and all(uv_p is not None for uv_p in lp_pc_uvs)
                    if use_pcurve:
                        # Check if the pcurve loop direction matches 3D loop points (or needs reversal on closed curves)
                        def _loop_uv_err(
                            uvs: list[Vec2 | None],
                            _lp: list[int] = lp,
                            _bss: Any = bss,
                        ) -> float:
                            err = 0.0
                            step_chk = max(1, len(_lp) // 12)
                            for ci in range(0, len(_lp), step_chk):
                                uvc = uvs[ci]
                                assert uvc is not None
                                err = max(
                                    err,
                                    _v_len(_v_sub(eval_bspline_surface(_bss, uvc[0], uvc[1]), local_verts[_lp[ci]])),
                                )
                            return err

                        sample_err = _loop_uv_err(lp_pc_uvs)
                        scale_diag = max(
                            1.0,
                            _v_len(
                                _v_sub(
                                    eval_bspline_surface(bss, bss.u_max, bss.v_max),
                                    eval_bspline_surface(bss, bss.u_min, bss.v_min),
                                )
                            ),
                        )
                        if sample_err > 0.05 * scale_diag:
                            use_pcurve = False

                    n_lp: list[int] = []
                    prev_uv: Vec2 | None = None
                    for idx_in_lp, vid in enumerate(lp):
                        if use_pcurve:
                            uv_c = lp_pc_uvs[idx_in_lp]
                            assert uv_c is not None
                            uv = uv_c
                        else:
                            pt = local_verts[vid]
                            uv = proj.project(pt, hint=prev_uv)
                            if prev_uv is not None:
                                uu, vv = uv
                                if u_closed and abs(uu - prev_uv[0]) > 0.45 * u_span:
                                    cand_u = bss.u_max if abs(uu - bss.u_min) < abs(uu - bss.u_max) else bss.u_min
                                    if _v_len(_v_sub(eval_bspline_surface(bss, cand_u, vv), pt)) < 1e-2:
                                        uu = cand_u
                                if v_closed and abs(vv - prev_uv[1]) > 0.45 * v_span:
                                    cand_v = bss.v_max if abs(vv - bss.v_min) < abs(vv - bss.v_max) else bss.v_min
                                    if _v_len(_v_sub(eval_bspline_surface(bss, uu, cand_v), pt)) < 1e-2:
                                        vv = cand_v
                                uv = (uu, vv)
                        prev_uv = uv
                        node_to_vid[nid] = vid
                        uv_nodes[nid] = uv
                        n_lp.append(nid)
                        nid += 1

                    if not use_pcurve and len(n_lp) >= 3 and (u_closed or v_closed):
                        u0, v0 = uv_nodes[n_lp[0]]
                        u1, v1 = uv_nodes[n_lp[1]]
                        if u_closed and abs(u0 - u1) > 0.45 * u_span:
                            cand_u = bss.u_max if abs(u0 - bss.u_min) < abs(u0 - bss.u_max) else bss.u_min
                            if (
                                _v_len(_v_sub(eval_bspline_surface(bss, cand_u, v0), local_verts[node_to_vid[n_lp[0]]]))
                                < 1e-2
                            ):
                                uv_nodes[n_lp[0]] = (cand_u, v0)
                        if v_closed and abs(v0 - v1) > 0.45 * v_span:
                            cand_v = bss.v_max if abs(v0 - bss.v_min) < abs(v0 - bss.v_max) else bss.v_min
                            if (
                                _v_len(
                                    _v_sub(
                                        eval_bspline_surface(bss, uv_nodes[n_lp[0]][0], cand_v),
                                        local_verts[node_to_vid[n_lp[0]]],
                                    )
                                )
                                < 1e-2
                            ):
                                uv_nodes[n_lp[0]] = (uv_nodes[n_lp[0]][0], cand_v)

                    node_loops.append(n_lp)

                # Fast-path ruling quad strip for extruded/ruled NURBS ribbons (one degree >= 2, other degree == 1)
                # Prevents ear-clipping from cutting straight diagonal chords across wavy S-curves!
                if len(node_loops) == 1 and (
                    (bss.u_degree >= 2 and bss.v_degree == 1) or (bss.v_degree >= 2 and bss.u_degree == 1)
                ):
                    lp0 = node_loops[0]
                    if bss.u_degree >= 2 and bss.v_degree == 1:
                        vals_lin = [uv_nodes[nd][1] for nd in lp0]
                        vmin_l, vmax_l = min(vals_lin), max(vals_lin)
                        tol_l = 1e-3 * max(1.0, vmax_l - vmin_l)
                        c_lo = sorted(
                            [nd for nd, vl in zip(lp0, vals_lin) if abs(vl - vmin_l) <= tol_l],
                            key=lambda nd: uv_nodes[nd][0],
                        )
                        c_hi = sorted(
                            [nd for nd, vl in zip(lp0, vals_lin) if abs(vl - vmax_l) <= tol_l],
                            key=lambda nd: uv_nodes[nd][0],
                        )
                        axis_idx = 0
                    else:
                        vals_lin = [uv_nodes[nd][0] for nd in lp0]
                        vmin_l, vmax_l = min(vals_lin), max(vals_lin)
                        tol_l = 1e-3 * max(1.0, vmax_l - vmin_l)
                        c_lo = sorted(
                            [nd for nd, vl in zip(lp0, vals_lin) if abs(vl - vmin_l) <= tol_l],
                            key=lambda nd: uv_nodes[nd][1],
                        )
                        c_hi = sorted(
                            [nd for nd, vl in zip(lp0, vals_lin) if abs(vl - vmax_l) <= tol_l],
                            key=lambda nd: uv_nodes[nd][1],
                        )
                        axis_idx = 1
                    if len(c_lo) >= 2 and len(c_hi) >= 2 and len(c_lo) + len(c_hi) == len(lp0):
                        ib, it = 0, 0
                        strip_items: list[tuple[int, int, int, Vec3]] = []
                        while ib < len(c_lo) - 1 or it < len(c_hi) - 1:
                            if ib == len(c_lo) - 1:
                                a, b, c = c_lo[ib], c_hi[it + 1], c_hi[it]
                                it += 1
                            elif it == len(c_hi) - 1:
                                a, b, c = c_lo[ib], c_lo[ib + 1], c_hi[it]
                                ib += 1
                            else:
                                if uv_nodes[c_lo[ib + 1]][axis_idx] <= uv_nodes[c_hi[it + 1]][axis_idx]:
                                    a, b, c = c_lo[ib], c_lo[ib + 1], c_hi[it]
                                    ib += 1
                                else:
                                    a, b, c = c_lo[ib], c_hi[it + 1], c_hi[it]
                                    it += 1
                            v0, v1, v2 = node_to_vid[a], node_to_vid[b], node_to_vid[c]
                            if len({v0, v1, v2}) == 3:
                                um = (uv_nodes[a][0] + uv_nodes[b][0] + uv_nodes[c][0]) / 3.0
                                vm = (uv_nodes[a][1] + uv_nodes[b][1] + uv_nodes[c][1]) / 3.0
                                strip_items.append(
                                    (v0, v1, v2, _v_scale(eval_bspline_surface_normal(bss, um, vm), sign))
                                )
                        _emit_oriented(strip_items)
                        continue

                # If a closed periodic loop runs around the pole of a hemisphere or cylinder with 1 loop at v=const,
                # check UV area; if degenerate (e.g. planar bilinear face with 2 holes or closed periodic tube), handle cleanly.
                outer_idx = max(
                    range(len(node_loops)), key=lambda i: abs(_signed_area_2d([uv_nodes[v] for v in node_loops[i]]))
                )
                outer_n = node_loops[outer_idx]
                holes_n = [node_loops[i] for i in range(len(node_loops)) if i != outer_idx]
                base_tris = _cdt_loops_2d(outer_n, holes_n, uv_nodes)
                _sliver = False
                _uv_bad = False
                if base_tris is None:
                    # The face's own (u, v) outline is unusable (two vertices on the same (u, v), or the outline
                    # crosses itself). Triangulate the outline in its best-fit plane instead.
                    _why0 = _CDT_WHY[0]
                    _p3 = {nd: local_verts[node_to_vid[nd]] for lp_n in node_loops for nd in lp_n}
                    _puv = _best_plane_uv(list(_p3.keys()), _p3)
                    if _puv is not None:
                        _oi2 = max(
                            range(len(node_loops)), key=lambda i: abs(_signed_area_2d([_puv[v] for v in node_loops[i]]))
                        )
                        base_tris = _cdt_loops_2d(
                            node_loops[_oi2], [node_loops[i] for i in range(len(node_loops)) if i != _oi2], _puv
                        )
                        if base_tris is not None:
                            _uv_bad = not _why0.startswith("two vertices")
                if base_tris is None and len(node_loops) == 1:
                    _zz = _zigzag_sliver(node_loops[0], {nd: local_verts[node_to_vid[nd]] for nd in node_loops[0]})
                    if _zz is not None:
                        base_tris = _zz
                        _sliver = True
                if base_tris is None:
                    combined_n = _bridge_holes_2d(outer_n, holes_n, uv_nodes) if holes_n else outer_n
                    base_tris = _ear_clip_2d(combined_n, uv_nodes)

                if not base_tris and len(loops) == 1 and bss.u_degree <= 1 and bss.v_degree <= 1:
                    # Fallback planar projection for degenerate UV bilinear faces
                    lp0 = loops[0]
                    p_a = local_verts[lp0[0]]
                    n_approx = eval_bspline_surface_normal(
                        bss, 0.5 * (bss.u_min + bss.u_max), 0.5 * (bss.v_min + bss.v_max)
                    )
                    n_eff = _v_scale(n_approx, sign)
                    u_h, v_h, _ = _plane_basis(n_eff)
                    puv = {
                        v: (_v_dot(_v_sub(local_verts[v], p_a), u_h), _v_dot(_v_sub(local_verts[v], p_a), v_h))
                        for v in lp0
                    }
                    for a, b, c in _ear_clip_2d(lp0, puv):
                        _emit_tri(a, b, c, n_eff)
                    continue

                if base_tris and (_sliver or _uv_bad):
                    final_tris = base_tris
                elif base_tris and _SAG_REL > 0.0:
                    # Refine until the triangles follow the surface within a tolerance. The fixed grid of at most
                    # 16 x 16 points below is far too coarse for a terrain-like surface with dozens of knot spans,
                    # and it never refines bilinear (twisted) patches.
                    _pos = {nd: local_verts[node_to_vid[nd]] for lp_n in node_loops for nd in lp_n}
                    _locked = set()
                    for lp_n in node_loops:
                        for _i in range(len(lp_n)):
                            _a, _b = lp_n[_i], lp_n[(_i + 1) % len(lp_n)]
                            _locked.add((_a, _b) if _a < _b else (_b, _a))
                    _xs = list(_pos.values())
                    _diag = _v_len(
                        (
                            max(p[0] for p in _xs) - min(p[0] for p in _xs),
                            max(p[1] for p in _xs) - min(p[1] for p in _xs),
                            max(p[2] for p in _xs) - min(p[2] for p in _xs),
                        )
                    )
                    _box = [nid]

                    def _alloc_node(
                        _p: Vec3, _uv: Vec2, _box: list[int] = _box, _n2v: dict[int, int] = node_to_vid
                    ) -> int:
                        _id = _box[0]
                        _box[0] += 1
                        _n2v[_id] = _alloc_vert(_p)
                        return _id

                    final_tris = _refine_sag(
                        base_tris,
                        uv_nodes,
                        _pos,
                        _locked,
                        lambda _u, _v, _s=bss: eval_bspline_surface(_s, _u, _v),
                        _alloc_node,
                        max(_SAG_REL_SPLINE * _diag, 1e-12),
                        max(_MAX_FACE_TRIS_SPLINE, 2 * len(base_tris)),
                    )
                    nid = _box[0]
                elif base_tris and (bss.u_degree >= 2 or bss.v_degree >= 2):
                    us_all = [uv_nodes[v][0] for lp in node_loops for v in lp]
                    vs_all = [uv_nodes[v][1] for lp in node_loops for v in lp]
                    u_lo, u_hi = min(us_all), max(us_all)
                    v_lo, v_hi = min(vs_all), max(vs_all)
                    nu_in = max(9, min(16, len(bss.u_distinct) * 4)) if bss.u_degree >= 2 else 4
                    nv_in = max(9, min(16, len(bss.v_distinct) * 4)) if bss.v_degree >= 2 else 4
                    candidates: list[tuple[int, Vec2]] = []
                    for iv in range(1, nv_in):
                        vv = v_lo + (v_hi - v_lo) * (iv / nv_in)
                        for iu in range(1, nu_in):
                            uu = u_lo + (u_hi - u_lo) * (iu / nu_in)
                            candidates.append((nid, (uu, vv)))
                            nid += 1
                    final_tris = refine_uv_triangulation(
                        base_tris, uv_nodes, node_loops, candidates, min_boundary_dist=0.035
                    )
                else:
                    final_tris = base_tris

                spline_items: list[tuple[int, int, int, Vec3]] = []
                for a, b, c in final_tris:
                    for nd in (a, b, c):
                        if nd not in node_to_vid:
                            uu, vv = uv_nodes[nd]
                            node_to_vid[nd] = _alloc_vert(eval_bspline_surface(bss, uu, vv))
                    v0, v1, v2 = node_to_vid[a], node_to_vid[b], node_to_vid[c]
                    if len({v0, v1, v2}) < 3:
                        continue
                    um = (uv_nodes[a][0] + uv_nodes[b][0] + uv_nodes[c][0]) / 3.0
                    vm = (uv_nodes[a][1] + uv_nodes[b][1] + uv_nodes[c][1]) / 3.0
                    exp_n = _v_scale(eval_bspline_surface_normal(bss, um, vm), sign)
                    spline_items.append((v0, v1, v2, exp_n))
                _emit_oriented(spline_items)

            else:
                warnings.append(f"Unsupported surface type '{stype}' on face ${fid} (skipped cleanly).")

        # curvature correction. For every triangle of an analytic curved face integrate the gap to
        # the true surface with the edge-midpoint rule: gap volume = area / 3 * (sum of the three edge-midpoint gaps).
        _marks2 = _face_marks + [(-1, len(local_faces))]
        _shell_corr = 0.0
        for (_f, _i0), (_, _i1) in itertools.pairwise(_marks2):
            if _i1 <= _i0:
                continue
            _sid = next(
                (
                    r
                    for r in _payload_refs(model.records[_f])
                    if r >= 0 and r in model.records and model.records[r].entity_type.endswith("-surface")
                ),
                None,
            )
            if _sid is None:
                continue
            _st = model.records[_sid].entity_type
            _nm = _payload_floats_and_vecs(model.records[_sid])
            _proj = None
            _pre = None
            _pre_fac = 1.0
            if _st == "sphere-surface" and len(_nm) >= 4:
                _c0 = (_nm[0], _nm[1], _nm[2])
                _R0 = abs(float(_nm[3]))

                def _proj(_m: Vec3, _c0: Vec3 = _c0, _R0: float = _R0) -> Vec3 | None:
                    _r = _v_sub(_m, _c0)
                    _l = _v_len(_r)
                    return _v_add(_c0, _v_scale(_r, _R0 / _l)) if _l > 1e-12 else None

            elif _st == "torus-surface" and len(_nm) >= 8:
                _c0 = (_nm[0], _nm[1], _nm[2])
                _n0 = _v_norm((_nm[3], _nm[4], _nm[5]))
                _RM, _rm0 = abs(float(_nm[6])), abs(float(_nm[7]))

                def _proj(
                    _m: Vec3, _c0: Vec3 = _c0, _n0: Vec3 = _n0, _RM: float = _RM, _rm0: float = _rm0
                ) -> Vec3 | None:
                    _r = _v_sub(_m, _c0)
                    _rad = _v_sub(_r, _v_scale(_n0, _v_dot(_r, _n0)))
                    _l = _v_len(_rad)
                    if _l < 1e-12:
                        return None
                    _cq = _v_add(_c0, _v_scale(_rad, _RM / _l))
                    _t = _v_sub(_m, _cq)
                    _lt = _v_len(_t)
                    return _v_add(_cq, _v_scale(_t, _rm0 / _lt)) if _lt > 1e-12 else None

            elif _st == "cone-surface" and len(_nm) >= 12:
                _c0 = (_nm[0], _nm[1], _nm[2])
                _n0 = _v_norm((_nm[3], _nm[4], _nm[5]))
                _rt0 = float(_nm[9]) if abs(_nm[9]) > 1e-12 else 1.0
                if abs(_rt0 - 1.0) > 1e-9:
                    # elliptical cross-section: squash the minor direction so the section becomes a circle,
                    # integrate the gap there, and scale the gap volume back by the same factor
                    _mj = (_nm[6], _nm[7], _nm[8])
                    _ue = _v_norm(_mj)
                    _ve = _v_norm(_v_cross(_n0, _ue))

                    def _pre(_p: Vec3, _c0: Vec3 = _c0, _ve: Vec3 = _ve, _rt0: float = _rt0) -> Vec3:
                        _r = _v_sub(_p, _c0)
                        return _v_add(_p, _v_scale(_ve, _v_dot(_r, _ve) * (1.0 / _rt0 - 1.0)))

                    _pre_fac = abs(_rt0)
                # radius as a linear function of height, fitted from the face's own vertices (all on the surface)
                _vs = {v for t in local_faces[_i0:_i1] for v in t}
                _zz, _rr = [], []
                for v in _vs:
                    _r = _v_sub(_pre(local_verts[v]) if _pre is not None else local_verts[v], _c0)
                    _z = _v_dot(_r, _n0)
                    _zz.append(_z)
                    _rr.append(_v_len(_v_sub(_r, _v_scale(_n0, _z))))
                _zm = sum(_zz) / len(_zz)
                _rmn = sum(_rr) / len(_rr)
                _szz = sum((z - _zm) ** 2 for z in _zz)
                _k0 = (
                    sum((z - _zm) * (r - _rmn) for z, r in zip(_zz, _rr)) / _szz
                    if abs(_nm[10]) > 1e-12 and _szz > 1e-18
                    else 0.0
                )

                def _proj(
                    _m: Vec3, _c0: Vec3 = _c0, _n0: Vec3 = _n0, _zm: float = _zm, _rmn: float = _rmn, _k0: float = _k0
                ) -> Vec3 | None:
                    _r = _v_sub(_m, _c0)
                    _z = _v_dot(_r, _n0)
                    _rad = _v_sub(_r, _v_scale(_n0, _z))
                    _l = _v_len(_rad)
                    if _l < 1e-12:
                        return None
                    return _v_add(_v_add(_c0, _v_scale(_n0, _z)), _v_scale(_rad, (_rmn + _k0 * (_z - _zm)) / _l))

            if _proj is None:
                continue
            _fc = 0.0
            _ok = True
            for _a, _b, _c in local_faces[_i0:_i1]:
                _pa, _pb, _pc = local_verts[_a], local_verts[_b], local_verts[_c]
                if _pre is not None:
                    _pa, _pb, _pc = _pre(_pa), _pre(_pb), _pre(_pc)
                _nn = _v_cross(_v_sub(_pb, _pa), _v_sub(_pc, _pa))
                _ar2 = _v_len(_nn)
                if _ar2 < 1e-300:
                    continue
                _nn = _v_scale(_nn, 1.0 / _ar2)
                _g = 0.0
                for _p, _q in ((_pa, _pb), (_pb, _pc), (_pc, _pa)):
                    _m = _v_scale(_v_add(_p, _q), 0.5)
                    _pp = _proj(_m)
                    if _pp is None:
                        _ok = False
                        break
                    _dv = _v_sub(_pp, _m)
                    if _v_len(_dv) > 0.2 * _v_len(_v_sub(_p, _q)):
                        _ok = False  # triangle far from the surface: the small-gap rule does not apply
                        break
                    _g += _v_dot(_dv, _nn)
                if not _ok:
                    break
                _fc += 0.5 * _ar2 / 3.0 * _g
            if _ok:
                _shell_corr += _fc * _pre_fac
        vol_corr[0] += _shell_corr * (abs(scale) * units_mm) ** 3

        # Apply body transform & units scaling, append to target mesh chunk
        out_verts = all_vertices if target_verts is None else target_verts
        out_faces = all_faces if target_faces is None else target_faces
        base_offset = len(out_verts)
        for pt in local_verts:
            out_verts.append(_apply_transform(pt, mat, trans, scale, units_mm))
        for i0, i1, i2 in local_faces:
            if flip_winding:
                out_faces.append((base_offset + i0, base_offset + i2, base_offset + i1))
            else:
                out_faces.append((base_offset + i0, base_offset + i1, base_offset + i2))

    body_ids = _collect_bodies()
    if not body_ids:
        warnings.append("No ACIS body entity found in model.")

    body_chunks: list[tuple[list[Vec3], list[tuple[int, int, int]], float]] = []
    for bid in body_ids:
        brec = model.records[bid]
        tref = _find_ref_by_type(model, brec, "transform")
        mat, trans, scale, reflect = _extract_transform(model, tref)
        lump_head = _find_ref_by_type(model, brec, "lump")
        bv: list[Vec3] = []
        bf: list[tuple[int, int, int]] = []
        corr_before = vol_corr[0]
        for lid in _walk_linked(lump_head, "lump", next_ref_slot=0):
            shell_head = _find_ref_by_type(model, model.records[lid], "shell")
            for sid in _walk_linked(shell_head, "shell", next_ref_slot=0):
                _tessellate_shell(sid, mat, trans, scale, flip_winding=reflect, target_verts=bv, target_faces=bf)
        if bf:
            body_chunks.append((bv, bf, vol_corr[0] - corr_before))

    selected_chunks = body_chunks
    if entity_type == "3DSOLID" and len(body_chunks) > 1:
        watertight_chunks = [
            chunk
            for chunk in body_chunks
            if compute_mesh_diagnostics(chunk[0], chunk[1], is_open_sheet=False).is_watertight_manifold
        ]
        if watertight_chunks and len(watertight_chunks) < len(body_chunks):
            selected_chunks = watertight_chunks

    for bv, bf, _bc in selected_chunks:
        base_off = len(all_vertices)
        all_vertices.extend(bv)
        for i0, i1, i2 in bf:
            all_faces.append((base_off + i0, base_off + i1, base_off + i2))

    is_open_sheet = entity_type in {
        "REGION",
        "SURFACE",
        "EXTRUDEDSURFACE",
        "REVOLVEDSURFACE",
        "SWEPTSURFACE",
        "LOFTEDSURFACE",
        "PLANESURFACE",
    } or (saw_double_sided and not saw_single_sided)
    diag = compute_mesh_diagnostics(all_vertices, all_faces, is_open_sheet=is_open_sheet)
    return MeshResult(
        name=name,
        vertices=all_vertices,
        faces=all_faces,
        warnings=warnings,
        diagnostics=diag,
        entity_type=entity_type,
        section=section,
        handle=handle,
        source_format=model.source_format,
        volume_correction=sum(chunk[2] for chunk in selected_chunks),
    )


@dataclass
class DxfInsertPlacement:
    block_name: str
    position: Vec3
    scale: Vec3
    rotation_deg: float


def extract_dxf_inserts(dxf_source: str | Path) -> list[DxfInsertPlacement]:
    """Extract DXF INSERT block placement transforms from SECTION ENTITIES."""
    if isinstance(dxf_source, Path):
        text = dxf_source.read_text(encoding="utf-8", errors="ignore")
    else:
        p = Path(dxf_source)
        text = p.read_text(encoding="utf-8", errors="ignore") if ("\n" not in dxf_source and p.exists()) else dxf_source

    raw_lines = _split_dxf_lines(text)
    pairs: list[tuple[int, str]] = []
    for i in range(0, len(raw_lines) - 1, 2):
        try:
            pairs.append((int(raw_lines[i].strip()), raw_lines[i + 1].rstrip("\r\n")))
        except ValueError:
            continue

    inserts: list[DxfInsertPlacement] = []
    in_ent = False
    exp_sec = False
    in_ins = False
    bname = ""
    px = py = pz = 0.0
    sx = sy = sz = 1.0
    rot = 0.0

    def _flush() -> None:
        nonlocal in_ins, bname, px, py, pz, sx, sy, sz, rot
        if in_ins and bname:
            inserts.append(DxfInsertPlacement(bname, (px, py, pz), (sx, sy, sz), rot))
        in_ins = False
        bname = ""
        px = py = pz = 0.0
        sx = sy = sz = 1.0
        rot = 0.0

    for c, v in pairs:
        sv = v.strip()
        if c == 0 and sv == "SECTION":
            exp_sec = True
            continue
        if exp_sec and c == 2:
            exp_sec = False
            in_ent = sv == "ENTITIES"
            continue
        exp_sec = False
        if not in_ent:
            continue
        if c == 0:
            _flush()
            if sv == "ENDSEC":
                in_ent = False
            elif sv == "INSERT":
                in_ins = True
            continue
        if not in_ins:
            continue
        if c == 2:
            bname = sv
        elif c == 10:
            px = float(sv)
        elif c == 20:
            py = float(sv)
        elif c == 30:
            pz = float(sv)
        elif c == 41:
            sx = float(sv)
        elif c == 42:
            sy = float(sv)
        elif c == 43:
            sz = float(sv)
        elif c == 50:
            rot = float(sv)
    _flush()
    return inserts


@dataclass
class LoadedAcisModel:
    name: str
    entity_type: str
    source_format: str
    model: AcisModel
    section: str = "ENTITIES"
    handle: str = ""
    block_name: str = ""
    insert_placement: DxfInsertPlacement | None = None


def _body_ids(model: AcisModel) -> list[int]:
    return [idx for idx, r in sorted(model.records.items()) if r.entity_type == "body"]


def _body_of_face(model: AcisModel, face: AcisRecord) -> int | None:
    """The body a face belongs to (face -> shell -> lump -> body), or None when the chain is broken."""
    rec: AcisRecord | None = face
    for prefix in ("shell", "lump", "body"):
        ref = _find_ref_by_type(model, rec, prefix) if rec is not None else None
        if ref is None:
            return None
        rec = model.records[ref]
        if prefix == "body":
            return ref
    return None


def _split_standalone_bodies(model: AcisModel) -> list[tuple[AcisModel, list[AcisRecord]]]:
    """One model per ACIS body, as AutoCAD's ACISIN makes one entity per body.

    A standalone .sat/.sab file can hold several bodies: the parts of an assembly, or a solid plus loose sheet
    faces. Building them as one model merges them into one entity, and sheet faces that repeat the solid's faces
    add the solid's volume a second time. Each returned model keeps all records (so subtype references stay
    valid); the lumps of the other bodies are unlinked from their body records. With a single body the model is
    returned unchanged. The second item of each pair is the list of the body's faces.
    """
    bodies = _body_ids(model)
    faces = [r for r in model.records.values() if r.entity_type == "face"]
    if len(bodies) <= 1:
        return [(model, faces)]
    owner = {id(f): _body_of_face(model, f) for f in faces}
    out: list[tuple[AcisModel, list[AcisRecord]]] = []
    for keep in bodies:
        records = dict(model.records)
        for other in bodies:
            if other == keep:
                continue
            rec = model.records[other]
            tokens = [
                ("ref", -1)
                if _is_ref(tk) and tk[1] in model.records and model.records[tk[1]].entity_type == "lump"
                else tk
                for tk in rec.tokens
            ]
            records[other] = replace(rec, tokens=tokens)
        sub = AcisModel(header=model.header, records=records, source_format=model.source_format)
        out.append((sub, [f for f in faces if owner[id(f)] == keep]))
    return out


def _infer_standalone_entity_type(model: AcisModel, faces: list[AcisRecord] | None = None) -> str:
    if faces is None:
        faces = [r for r in model.records.values() if r.entity_type == "face"]
    if not faces:
        return "3DSOLID"
    double_count = sum(1 for f in faces if _face_is_double_sided(f))
    if double_count == len(faces):
        return "SURFACE"
    if len(faces) == 1:
        coedges = [r for r in model.records.values() if _is_coedge_type(r.entity_type)]
        if coedges:
            return "SURFACE"
    return "3DSOLID"


def load_acis_models(
    path: str | Path,
    include_blocks: bool = True,
    resolve_inserts: bool = True,
) -> list[LoadedAcisModel]:
    """Load parsed AcisModel entities from a .dxf, .sat, or .sab file (or raw text)."""
    is_standalone = False
    base_stem = "ACIS_Solid"
    if isinstance(path, Path):
        base_stem = path.stem
        is_standalone = path.suffix.lower() in (".sat", ".sab")
        if not is_standalone and path.is_file():
            head = path.read_bytes()[:32]
            if head.startswith(SAB_MAGIC_PREFIXES):
                is_standalone = True
    elif isinstance(path, str) and "\n" not in path:
        p = Path(path)
        if p.exists() and p.is_file():
            base_stem = p.stem
            is_standalone = p.suffix.lower() in (".sat", ".sab")
            if not is_standalone and p.read_bytes()[:32].startswith(SAB_MAGIC_PREFIXES):
                is_standalone = True

    extracted = extract_dxf_3dsolids(path, include_blocks=(include_blocks or resolve_inserts))
    inserts = [] if is_standalone or not resolve_inserts else extract_dxf_inserts(path)

    results: list[LoadedAcisModel] = []
    block_models: dict[str, list[LoadedAcisModel]] = {}

    for idx, ent in enumerate(extracted, 1):
        model = parse_acis_sab(ent.sab_bytes) if ent.format_kind == "sab" else parse_acis_sat(ent.sat_text)
        if is_standalone:
            parts = _split_standalone_bodies(model)
            named = [
                (base_stem if k == 0 else f"{base_stem}_body{k + 1}", sub, _infer_standalone_entity_type(sub, faces))
                for k, (sub, faces) in enumerate(parts)
            ]
        else:
            sec_tag = f"_{ent.section}" if ent.section != "ENTITIES" else ""
            named = [(f"{ent.entity_type}{sec_tag}_{ent.handle or idx}", model, ent.entity_type)]

        for name, sub_model, entity_type in named:
            lm = LoadedAcisModel(
                name=name,
                entity_type=entity_type,
                source_format=sub_model.source_format,
                model=sub_model,
                section=ent.section,
                handle=ent.handle,
                block_name=ent.block_name,
            )
            if ent.section == "BLOCKS":
                block_models.setdefault(ent.block_name, []).append(lm)
                if include_blocks:
                    results.append(lm)
            else:
                results.append(lm)

    if resolve_inserts and inserts:
        for ins_i, ins in enumerate(inserts, 1):
            for bm in block_models.get(ins.block_name, []):
                results.append(
                    LoadedAcisModel(
                        name=f"{bm.name}_INS{ins_i}",
                        entity_type=bm.entity_type,
                        source_format=bm.source_format,
                        model=bm.model,
                        section="INSERT",
                        handle=bm.handle,
                        block_name=bm.block_name,
                        insert_placement=ins,
                    )
                )
    return results


def _apply_insert_placement(
    mesh: MeshResult,
    ins: DxfInsertPlacement,
    instance_idx: int,
    name: str | None = None,
) -> MeshResult:
    rad = math.radians(ins.rotation_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    sx, sy, sz = ins.scale
    tx, ty, tz = ins.position
    flip = (sx * sy * sz) < 0.0
    verts: list[Vec3] = []
    for vx, vy, vz in mesh.vertices:
        x1, y1, z1 = vx * sx, vy * sy, vz * sz
        xr = x1 * ca - y1 * sa + tx
        yr = x1 * sa + y1 * ca + ty
        zr = z1 + tz
        verts.append((xr, yr, zr))
    faces = [(a, c, b) for a, b, c in mesh.faces] if flip else list(mesh.faces)
    diag = compute_mesh_diagnostics(verts, faces, is_open_sheet=mesh.diagnostics.is_open_sheet)
    return MeshResult(
        name=name or f"{mesh.name}_INS{instance_idx}",
        vertices=verts,
        faces=faces,
        warnings=list(mesh.warnings),
        diagnostics=diag,
        entity_type=mesh.entity_type,
        section="INSERT",
        handle=mesh.handle,
        source_format=mesh.source_format,
    )


def dxf_to_acis_meshes(
    dxf_source: str | Path,
    angular_segments: int = 32,
    include_blocks: bool = True,
    resolve_block_inserts: bool = False,
    resolve_inserts: bool | None = None,
    apply_header_units: bool = True,
) -> list[MeshResult]:
    """Extract all ACIS 3DSOLID/REGION/BODY/SURFACE entities from a DXF/SAT/SAB and tessellate each."""
    eff_resolve = resolve_block_inserts if resolve_inserts is None else resolve_inserts
    loaded = load_acis_models(dxf_source, include_blocks=include_blocks, resolve_inserts=eff_resolve)
    results: list[MeshResult] = []
    cached_by_model: dict[int, MeshResult] = {}

    for lm in loaded:
        mkey = id(lm.model)
        if mkey not in cached_by_model:
            cached_by_model[mkey] = tessellate_acis_model(
                lm.model,
                name=lm.name,
                angular_segments=angular_segments,
                entity_type=lm.entity_type,
                section=lm.section if lm.insert_placement is None else "BLOCKS",
                handle=lm.handle,
                apply_header_units=apply_header_units,
            )
        base_mesh = cached_by_model[mkey]
        if lm.insert_placement is not None:
            results.append(_apply_insert_placement(base_mesh, lm.insert_placement, 1, name=lm.name))
        else:
            results.append(base_mesh)
    return results


def merge_meshes(meshes: list[MeshResult], name: str = "ACIS_Combined") -> MeshResult:
    """Merge one or more MeshResult instances into a single combined MeshResult."""
    if not meshes:
        diag = compute_mesh_diagnostics([], [], is_open_sheet=False)
        return MeshResult(name=name, vertices=[], faces=[], warnings=[], diagnostics=diag)
    if len(meshes) == 1:
        return meshes[0]

    all_verts: list[Vec3] = []
    all_faces: list[tuple[int, int, int]] = []
    all_warnings: list[str] = []
    for m in meshes:
        offset = len(all_verts)
        all_verts.extend(m.vertices)
        for i0, i1, i2 in m.faces:
            all_faces.append((offset + i0, offset + i1, offset + i2))
        all_warnings.extend(m.warnings)

    all_open = all(m.diagnostics.is_open_sheet for m in meshes)
    diag = compute_mesh_diagnostics(all_verts, all_faces, is_open_sheet=all_open)
    return MeshResult(
        name=name,
        vertices=all_verts,
        faces=all_faces,
        warnings=all_warnings,
        diagnostics=diag,
        entity_type=meshes[0].entity_type,
        section=meshes[0].section,
        handle=meshes[0].handle,
        source_format=meshes[0].source_format,
    )


# ---------------------------------------------------------------------------
# OBJ / STL / GLB Exporters & FreeCAD Integration Hooks
# ---------------------------------------------------------------------------


def export_stl(mesh: MeshResult, out_path: str | Path) -> Path:
    """Export MeshResult as a binary STL file."""
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    header = f"dxf-acis binary STL: {mesh.name}".encode("ascii", errors="replace")[:80].ljust(80, b"\x00")
    buf = bytearray(header)
    buf.extend(struct.pack("<I", len(mesh.faces)))
    verts = mesh.vertices
    for i0, i1, i2 in mesh.faces:
        v0, v1, v2 = verts[i0], verts[i1], verts[i2]
        fn_raw = _tri_normal(v0, v1, v2)
        fn = _v_norm(fn_raw) if _v_len(fn_raw) > 1e-15 else (0.0, 0.0, 0.0)
        buf.extend(
            struct.pack(
                "<3f3f3f3fH",
                fn[0],
                fn[1],
                fn[2],
                v0[0],
                v0[1],
                v0[2],
                v1[0],
                v1[1],
                v1[2],
                v2[0],
                v2[1],
                v2[2],
                0,
            )
        )
    p.write_bytes(bytes(buf))
    return p


def export_obj(mesh: MeshResult, out_path: str | Path) -> Path:
    """Export MeshResult to Wavefront OBJ with 1-based face indices."""
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# Clean-room ACIS mesh: {mesh.name}", f"o {mesh.name}"]
    for vx, vy, vz in mesh.vertices:
        lines.append(f"v {vx:.6f} {vy:.6f} {vz:.6f}")
    for i0, i1, i2 in mesh.faces:
        lines.append(f"f {i0 + 1} {i1 + 1} {i2 + 1}")
    p.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return p


def export_glb(mesh: MeshResult, out_path: str | Path) -> Path:
    """Export MeshResult as indexed binary glTF 2.0 (.glb) sharing exact manifold vertex indices."""
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    verts = mesh.vertices
    faces = mesh.faces
    v_count = len(verts)

    accum: list[list[float]] = [[0.0, 0.0, 0.0] for _ in range(v_count)]
    for i0, i1, i2 in faces:
        fn = _tri_normal(verts[i0], verts[i1], verts[i2])
        for vid in (i0, i1, i2):
            accum[vid][0] += fn[0]
            accum[vid][1] += fn[1]
            accum[vid][2] += fn[2]

    norms: list[Vec3] = [_v_norm((ax, ay, az)) for ax, ay, az in accum]

    pos_bytes = bytearray()
    norm_bytes = bytearray()
    min_xyz = [float("inf"), float("inf"), float("inf")]
    max_xyz = [float("-inf"), float("-inf"), float("-inf")]

    for vx, vy, vz in verts:
        pos_bytes.extend(struct.pack("<fff", vx, vy, vz))
        min_xyz[0], min_xyz[1], min_xyz[2] = min(min_xyz[0], vx), min(min_xyz[1], vy), min(min_xyz[2], vz)
        max_xyz[0], max_xyz[1], max_xyz[2] = max(max_xyz[0], vx), max(max_xyz[1], vy), max(max_xyz[2], vz)

    for nx, ny, nz in norms:
        norm_bytes.extend(struct.pack("<fff", nx, ny, nz))

    idx_bytes = bytearray()
    for i0, i1, i2 in faces:
        idx_bytes.extend(struct.pack("<III", i0, i1, i2))

    bin_chunk = bytes(pos_bytes + norm_bytes + idx_bytes)
    pad_len = (4 - (len(bin_chunk) % 4)) % 4
    bin_chunk += b"\x00" * pad_len

    pos_len = len(pos_bytes)
    norm_len = len(norm_bytes)
    idx_len = len(idx_bytes)

    gltf = {
        "asset": {"version": "2.0", "generator": "dxf-acis 0.1.0"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": mesh.name}],
        "meshes": [
            {
                "name": mesh.name,
                "primitives": [{"attributes": {"POSITION": 0, "NORMAL": 1}, "indices": 2, "mode": 4}],
            }
        ],
        "buffers": [{"byteLength": len(bin_chunk)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": pos_len, "target": 34962},
            {"buffer": 0, "byteOffset": pos_len, "byteLength": norm_len, "target": 34962},
            {"buffer": 0, "byteOffset": pos_len + norm_len, "byteLength": idx_len, "target": 34963},
        ],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": v_count,
                "type": "VEC3",
                "min": min_xyz if v_count else [0.0, 0.0, 0.0],
                "max": max_xyz if v_count else [0.0, 0.0, 0.0],
            },
            {"bufferView": 1, "componentType": 5126, "count": v_count, "type": "VEC3"},
            {"bufferView": 2, "componentType": 5125, "count": len(faces) * 3, "type": "SCALAR"},
        ],
    }
    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    j_pad = (4 - (len(json_bytes) % 4)) % 4
    json_bytes += b" " * j_pad

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_chunk)
    header = struct.pack("<4sII", b"glTF", 2, total_len)
    chunk0 = struct.pack("<II", len(json_bytes), 0x4E4F534A) + json_bytes
    chunk1 = struct.pack("<II", len(bin_chunk), 0x004E4942) + bin_chunk
    p.write_bytes(header + chunk0 + chunk1)
    return p


def import_dxf_3dsolids_into_freecad(
    doc: Any,
    dxf_path: str | Path,
    angular_segments: int = 32,
    as_part_shape: bool = False,
    include_blocks: bool = False,
) -> list[Any]:
    """Drop-in FreeCAD Draft/importDXF helper creating Mesh::Feature or Part::Feature objects.

    When as_part_shape=True, uses FreeCAD's Part module (OpenCASCADE) to sew/solidify into a
    parametric Part::Feature where supported, falling back cleanly to Mesh::Feature otherwise.
    """
    import Mesh  # type: ignore

    created: list[Any] = []
    for res in dxf_to_acis_meshes(dxf_path, angular_segments=angular_segments, include_blocks=include_blocks):
        if not res.faces:
            continue
        tri_pts = [[res.vertices[i0], res.vertices[i1], res.vertices[i2]] for i0, i1, i2 in res.faces]
        mesh_obj = Mesh.Mesh(tri_pts)
        if as_part_shape:
            try:
                import Part  # type: ignore

                shape = Part.Shape()
                shape.makeShapeFromMesh(mesh_obj.Topology, 0.05)
                if not res.diagnostics.is_open_sheet and res.diagnostics.is_watertight_manifold:
                    shape = Part.makeSolid(shape)
                feat = doc.addObject("Part::Feature", res.name)
                feat.Shape = shape
                created.append(feat)
                continue
            except Exception:  # noqa: BLE001
                res.warnings.append(f"Part::Feature fallback to Mesh::Feature for {res.name}.")
        feat = doc.addObject("Mesh::Feature", res.name)
        feat.Mesh = mesh_obj
        created.append(feat)
    return created
