#!/usr/bin/env python3
"""Compatibility wrapper for the renamed multi-frame assembly demo."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
NEW_SCRIPT = ROOT / "assembly_demo" / "run_multi_frame_assembly_demo.py"


def main() -> None:
    print(
        "NOTE: run_antenna_sequence_demo.py has been renamed conceptually. "
        "This project now assembles multiple full hex-frame modules, not small antenna modules. "
        "Forwarding to run_multi_frame_assembly_demo.py.",
        flush=True,
    )
    subprocess.run([sys.executable, str(NEW_SCRIPT), *sys.argv[1:]], cwd=ROOT, check=True)


if __name__ == "__main__":
    main()
