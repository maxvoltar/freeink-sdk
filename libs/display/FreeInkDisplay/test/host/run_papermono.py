#!/usr/bin/env python3
"""Run the Paper Mono driver's gray menu checks with a recording bus."""
from pathlib import Path
import os
import shutil
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[1]
with tempfile.TemporaryDirectory(prefix="freeink-papermono-test-") as directory:
    root = Path(directory)
    for folder in ("src/driver", "src/bus", "include"):
        (root / folder).mkdir(parents=True)
    for name in ("PaperMonoDriver.cpp", "PaperMonoDriver.h", "PanelDriver.h"):
        shutil.copy2(LIB / "src/driver" / name, root / "src/driver" / name)
    shutil.copy2(LIB / "include/GrayscaleCapabilities.h", root / "include/GrayscaleCapabilities.h")
    shutil.copy2(HERE / "pro_stubs/EpdBus.h", root / "src/bus/EpdBus.h")
    for name in ("Arduino.h", "BoardConfig.h", "SPI.h", "esp_heap_caps.h", "sdkconfig.h"):
        shutil.copy2(HERE / "pro_stubs" / name, root / name)
    exe = root / "papermono"
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Wno-unused-parameter",
                    "-Wno-unused-function", "-DARDUINO=1", "-DDRAM_ATTR=", "-DBOARD_HAS_PSRAM=1", "-DFREEINK_DEVICE_PAPERMONO=1",
                    "-I" + str(root), "-I" + str(root / "include"), str(HERE / "test_papermono.cpp"),
                    str(root / "src/driver/PaperMonoDriver.cpp"), "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)
