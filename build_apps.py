#!/usr/bin/env python3
"""Build packed ICAP ABI v3 decoder bundles (fits ALL 6 decoders into just 2 app slots!)."""
import pathlib
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parent
SDK = ROOT / "icap-sdk"
TOOLS = SDK / "tools"
OUT = HERE / "dist"
OUT.mkdir(exist_ok=True)

GCC = r"C:\Users\james\.cache\open705\gcc-arm-none-eabi-9-2020-q2-update\bin\arm-none-eabi-gcc.exe"
CFLAGS = [
    "-mcpu=cortex-a9", "-marm", "-mfpu=neon-vfpv3", "-mfloat-abi=hard",
    "-O2", "-ffreestanding", "-nostdlib", "-fno-builtin",
    "-fno-pic", "-mword-relocations", "-fno-common",
    "-fno-tree-loop-distribute-patterns", "-fno-section-anchors",
    "-Wall", f"-I{SDK}",
]
LDFLAGS = [
    "-nostdlib", "-T", str(TOOLS / "app.ld"),
    "-Wl,--emit-relocs", "-Wl,--no-dynamic-linker",
]

start_o = OUT / "icap_start.o"
subprocess.check_call([GCC] + CFLAGS + ["-c", str(TOOLS / "icap_start.S"), "-o", str(start_o)])

APPS = [
    ("digi1.c", "DIGI1.APP", "DIGI1", ["RTTW:usbd", "NAVT:usbd", "CWDC:usbd", "PSK3:usbd"]),
    ("digi2.c", "DIGI2.APP", "DIGI2", ["POCS:keep", "WFAX:usbd"]),
]

for src, app_name, disp_name, modes in APPS:
    obj = OUT / f"{src}.o"
    elf = OUT / f"{src}.elf"
    out_app = OUT / app_name
    subprocess.check_call([GCC] + CFLAGS + ["-c", str(HERE / src), "-o", str(obj)])
    subprocess.check_call([GCC] + CFLAGS + LDFLAGS + [str(start_o), str(obj), "-lgcc", "-o", str(elf)])
    cmd = [
        sys.executable, str(TOOLS / "mkapp.py"),
        str(elf), str(out_app),
        "--name", disp_name,
        "--models", "3",
        "--stack", "8192",
        "--abi", "3",
        "--background",
    ]
    for m in modes:
        cmd += ["--mode", m]
    subprocess.check_call(cmd)
    print(f"Built {out_app} ({out_app.stat().st_size} bytes)")
