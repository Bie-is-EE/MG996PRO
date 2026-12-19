# -*- mode: python ; coding: utf-8 -*-
#
# PyInstaller spec: MG996Pro调试 -> single Windows .exe
#
# 在 host_ui/ 目录下由 build_exe.bat 调用：
#   python -m PyInstaller --noconfirm --clean \
#       --distpath dist --workpath build MG996Pro调试.spec
#
import os

hiddenimports = [
    "serial.tools.list_ports",
    "serial.tools.list_ports_common",
]
if os.name == "nt":
    hiddenimports += [
        "serial.serialwin32",
        "serial.win32",
        "serial.tools.list_ports_windows",
    ]
else:
    hiddenimports += [
        "serial.serialposix",
        "serial.tools.list_ports_posix",
        "serial.tools.list_ports_linux",
    ]

a = Analysis(
    ["plot_server.py"],
    pathex=[],
    binaries=[],
    datas=[],
    hiddenimports=hiddenimports,
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[],
    noarchive=False,
)
pyz = PYZ(a.pure)

exe = EXE(
    pyz,
    a.scripts,
    a.binaries,
    a.datas,
    [],
    name="MG996Pro调试",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=False,
    console=True,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
)
