"""Build a fresh Windows onedir release from the current working tree."""

import argparse
from datetime import datetime, timezone
import importlib.metadata
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
TOOLS = ROOT / 'build' / 'packaging-tools'
APP_NAME = 'SurfaceScanPlanner'


def checked(command, **kwargs):
    subprocess.run([str(part) for part in command], check=True, **kwargs)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--version', default='dev')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--install-tools', action='store_true')
    parser.add_argument('--console', action='store_true')
    args = parser.parse_args(argv)
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9._-]{0,63}', args.version):
        parser.error('version must contain only letters, digits, dot, underscore or hyphen (1-64 characters)')
    if sys.platform != 'win32':
        parser.error('build this Windows application on Windows')

    from runtime_environment import configure_runtime
    configure_runtime()
    from app_bootstrap import preflight, _print_summary
    summary = preflight()
    _print_summary(summary)

    # Isolate build tools from the working CAD environment. Never install or
    # upgrade CAD, NumPy or Qt dependencies here.
    if args.install_tools:
        checked([sys.executable, '-m', 'pip', '--isolated', 'install', '--upgrade',
                 '--target', TOOLS, '-r', ROOT / 'config/requirements-build.txt'])
    if TOOLS.is_dir():
        sys.path.insert(0, str(TOOLS))
    try:
        import PyInstaller
        import PyInstaller.building.build_main
    except ImportError as error:
        raise RuntimeError('PyInstaller is missing. Run build_software.cmd -InstallTools once, '
                           'then reuse build_software.cmd for later builds.') from error
    if PyInstaller.__version__ != '6.17.0':
        raise RuntimeError('Expected PyInstaller 6.17.0; run build_software.cmd -InstallTools.')
    print('PyInstaller: ' + PyInstaller.__version__, flush=True)
    if args.check:
        return 0

    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    release_name = '{}-{}-{}'.format(APP_NAME, args.version, stamp)
    work = ROOT / 'build' / release_name
    destination = ROOT / 'dist' / release_name
    work.mkdir(parents=True, exist_ok=False)
    destination.mkdir(parents=True, exist_ok=False)

    import OCC
    occ_root = Path(OCC.__file__).resolve().parent
    occ_prefix = Path(os.environ.get('SCANNING_APP_OCC_PREFIX') or sys.prefix)
    # Ensure analysis subprocesses see exactly the same cross-prefix packages.
    env = os.environ.copy()
    # Hook analysis uses fresh Python children: propagate DLL registrations as
    # well as import paths, including the supported cross-prefix workaround.
    (work / 'sitecustomize.py').write_text(
        'from runtime_environment import configure_runtime\nconfigure_runtime()\n', encoding='utf-8')
    python_paths = [str(work), str(ROOT), str(TOOLS), str(occ_root.parent)]
    if env.get('PYTHONPATH'):
        python_paths.append(env['PYTHONPATH'])
    env['PYTHONPATH'] = os.pathsep.join(python_paths)
    env['PYTHONNOUSERSITE'] = '1'
    env['PYTHONUSERBASE'] = str(work / 'unused-userbase')
    env['PYINSTALLER_CONFIG_DIR'] = str(ROOT / 'build/pyinstaller-cache')
    env['PATH'] = str(occ_prefix / 'Library/bin') + os.pathsep + env['PATH']
    env['SCANNING_BUILD_WORK'] = str(work)
    env['SCANNING_BUILD_CONSOLE'] = '1' if args.console else '0'
    env['SCANNING_BUILD_QT'] = summary['qt']
    env['QT_API'] = summary['qt'].lower()

    metadata = {
        'application': APP_NAME, 'version': args.version, 'built_at_utc': stamp,
        'git_commit': None, 'git_dirty': None, 'environment': summary,
        'pyinstaller': PyInstaller.__version__,
        'hooks': importlib.metadata.version('pyinstaller-hooks-contrib'),
        'validation': 'pending',
    }
    try:
        metadata['git_commit'] = subprocess.check_output(
            ['git', 'rev-parse', 'HEAD'], cwd=str(ROOT), stderr=subprocess.DEVNULL,
            text=True).strip()
        metadata['git_dirty'] = bool(subprocess.check_output(
            ['git', 'status', '--porcelain'], cwd=str(ROOT), stderr=subprocess.DEVNULL,
            text=True).strip())
    except (OSError, subprocess.CalledProcessError):
        pass
    (work / 'build-runtime.json').write_text(
        json.dumps({'qt': summary['qt']}, indent=2), encoding='utf-8')
    print('Building current working tree into: ' + str(destination), flush=True)
    checked([sys.executable, '-m', 'PyInstaller', '--noconfirm',
             '--distpath', destination, '--workpath', work / 'pyinstaller',
             ROOT / 'config/SurfaceScanPlanner.spec'], cwd=str(ROOT), env=env)

    application = destination / APP_NAME
    executable = application / (APP_NAME + '.exe')
    shutil.copy2(ROOT / 'docs/user/PACKAGING.md', application / 'PACKAGING.md')
    (application / 'check_environment.cmd').write_text(
        '@echo off\r\ncd /d "%~dp0"\r\n"%~dp0' + APP_NAME +
        '.exe" --check\r\nexit /b %ERRORLEVEL%\r\n', encoding='ascii')
    report = work / 'frozen-check.json'
    # Deliberately strip development paths for the bundled executable's check.
    clean_env = env.copy()
    for key in list(clean_env):
        if (key.startswith(('SCANNING_', 'CSF_', 'QT_', 'PYTHON', 'CONDA'))
                or key in {'CASROOT', 'OCCT_ESSENTIALS_ROOT', 'ROBODK_API_PATH', 'ROBODK_INSTALL_DIR'}):
            clean_env.pop(key, None)
    system_root = clean_env.get('SystemRoot', r'C:\Windows')
    clean_env['PATH'] = os.pathsep.join([system_root, str(Path(system_root) / 'System32')])
    clean_env['LOCALAPPDATA'] = str(work / 'test-user')
    checked([executable, '--check', '--check-report', report],
            cwd=str(work), env=clean_env, timeout=180)
    result = json.loads(report.read_text(encoding='utf-8'))
    if result['status'] != 'passed':
        raise RuntimeError('Frozen dependency check failed: ' + str(report))
    metadata['validation'] = result
    (application / 'build-info.json').write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2), encoding='utf-8')
    print('PASS: bundled dependency and resource check (development paths removed).', flush=True)
    print('Release folder: ' + str(application), flush=True)
    print('Distribute the WHOLE folder. RoboDK remains a separate optional installation.', flush=True)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, OSError, subprocess.SubprocessError) as error:
        print('[BUILD ERROR] ' + str(error), file=sys.stderr)
        raise SystemExit(1)
