"""Allow running via `python -m tools.longitudinal_cal` or `python tools/longitudinal_cal`."""
from __future__ import annotations

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from longitudinal_cal.cli import main
else:
    from .cli import main

if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
