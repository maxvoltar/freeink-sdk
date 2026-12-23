#!/usr/bin/env python3
"""Verify optimized text AA against a scalar charge model under sanitizers."""
from pathlib import Path
import os
import subprocess
import tempfile

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory(prefix="freeink-text-aa-") as directory:
    # With and without the X4 Pro's UI gray (FREEINK_DEVICE_X4PRO).
    for x4pro in ("0", "1"):
        exe = Path(directory) / ("text-aa-" + x4pro)
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-g",
                        "-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-DBOARD_HAS_PSRAM=1",
                        "-DFREEINK_DEVICE_X4PRO=" + x4pro,
                        "-I" + str(here / "pro_stubs"), "-I" + str(here.parents[1] / "src/driver"),
                        str(here / "test_text_aa.cpp"), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)
