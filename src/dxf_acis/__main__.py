# SPDX-License-Identifier: LGPL-2.1-or-later
"""Enable `python3 -m dxf_acis` CLI invocation."""

from __future__ import annotations

from .cli import main

if __name__ == "__main__":
    raise SystemExit(main())
