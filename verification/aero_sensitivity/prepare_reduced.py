#!/usr/bin/env python3
"""Compatibility entry: the former half-coefficient experiment is superseded by support25."""
from pathlib import Path
import runpy
root=Path(__file__).resolve().parents[2]
runpy.run_path(str(root/'verification/aero_support25/prepare.py'),run_name='__main__')
