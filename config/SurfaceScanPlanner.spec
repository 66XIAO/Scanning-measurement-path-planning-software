# -*- mode: python ; coding: utf-8 -*-
"""Versioned onedir build; invoke through build_software.cmd."""
import os
import json
from pathlib import Path
import sys

from PyInstaller.utils.hooks import collect_data_files, collect_submodules
from PyInstaller.utils.hooks import qt

ROOT = Path(SPECPATH).parent
sys.path.insert(0, str(ROOT))
from runtime_environment import configure_runtime
configure_runtime()
import OCC

WORK = Path(os.environ['SCANNING_BUILD_WORK'])
BINDING = os.environ['SCANNING_BUILD_QT']
PREFIX = Path(os.environ.get('SCANNING_APP_OCC_PREFIX') or sys.prefix)
datas = [(str(ROOT / 'assets'), 'assets'), (str(ROOT / 'locales'), 'locales'),
         (str(WORK / 'build-runtime.json'), '.')]
binaries = []

# Seed all OpenCASCADE components. PyInstaller follows their DLL dependencies;
# it must also know about components loaded indirectly by PythonOCC.
native_dirs = [PREFIX / 'Library/bin', Path(OCC.__file__).parent / 'Core']
for directory in native_dirs:
    binaries.extend((str(path), '.') for path in directory.glob('TK*.dll'))

# Conda's NumPy/MKL can load CPU-specific DLLs by name at runtime. The stock
# Conda hook only sees sys.prefix; follow the actual NumPy provider's metadata
# so the supported external OCC prefix does not lose numerical dependencies.
import numpy
for numpy_prefix in Path(numpy.__file__).resolve().parents:
    if not (numpy_prefix / 'conda-meta').is_dir():
        continue
    records = {}
    for record_path in (numpy_prefix / 'conda-meta').glob('*.json'):
        record = json.loads(record_path.read_text(encoding='utf-8'))
        records[record['name']] = record
    pending, visited = ['numpy'], {'python'}
    while pending:
        name = pending.pop()
        if name in visited or name not in records:
            continue
        visited.add(name)
        record = records[name]
        pending.extend(dependency.split()[0] for dependency in record.get('depends', []))
        for filename in record.get('files', []):
            normalized = filename.replace('\\', '/')
            if normalized.lower().startswith('library/bin/') and normalized.lower().endswith('.dll'):
                path = numpy_prefix / filename
                if path.is_file():
                    binaries.append((str(path), '.'))
    break
for candidate in (PREFIX / 'Library/share/opencascade/resources',
                  PREFIX / 'Library/share/oce/src'):
    if (candidate / 'Shaders').is_dir():
        datas.append((str(candidate), 'occt-resources'))
        break
else:
    raise RuntimeError('OpenCASCADE resources (Shaders/UnitsAPI) not found in ' + str(PREFIX))
datas += collect_data_files('OCC', includes=['LICENSE', 'AUTHORS'])

# Some relocated Conda Qt packages report nonexistent QLibraryInfo paths.
# Correct only the build-time hook's discovery table, leaving the install alone.
info = qt.pyside6_library_info if BINDING == 'PySide6' else qt.pyqt5_library_info
if info.version:
    qt_subdir = 'qt6' if BINDING == 'PySide6' else 'qt'
    plugins = PREFIX / 'Library/lib' / qt_subdir / 'plugins'
    if not Path(info.location['PluginsPath']).is_dir() and plugins.is_dir():
        info.location.update({
            'PrefixPath': str(PREFIX / 'Library'),
            'BinariesPath': str(PREFIX / 'Library/bin'),
            'LibrariesPath': str(PREFIX / 'Library/bin'),
            'PluginsPath': str(plugins),
            'TranslationsPath': str(PREFIX / 'Library/translations'),
        })
        info.qt_lib_dir = (PREFIX / 'Library/bin').resolve()

hiddenimports = collect_submodules('OCC.Core') + collect_submodules('OCC.Extend')
hiddenimports += ['main', 'ABC', 'OCC.Display.qtDisplay']
hiddenimports += [BINDING + '.' + module for module in
                  ('QtCore', 'QtGui', 'QtWidgets', 'QtOpenGL', 'QtSvg')]
if BINDING == 'PySide6':
    hiddenimports.append('PySide6.QtOpenGLWidgets')
excludes = [binding for binding in ('PyQt5', 'PyQt6', 'PySide2', 'PySide6') if binding != BINDING]
excludes += ['wx', 'tkinter', 'IPython', 'jupyter', 'pytest', 'sitecustomize']

a = Analysis([str(ROOT / 'scripts/frozen_entry.py')], pathex=[str(ROOT)],
             binaries=binaries, datas=datas, hiddenimports=hiddenimports,
             excludes=excludes, hooksconfig={'matplotlib': {'backends': ['Agg']}},
             noarchive=False)
pyz = PYZ(a.pure)
exe = EXE(pyz, a.scripts, [], exclude_binaries=True, name='SurfaceScanPlanner',
          console=os.environ.get('SCANNING_BUILD_CONSOLE') == '1',
          debug=False, strip=False, upx=False, contents_directory='_internal')
coll = COLLECT(exe, a.binaries, a.datas, strip=False, upx=False, name='SurfaceScanPlanner')
