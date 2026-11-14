"""Frozen entry point with writable logs and a machine-readable release check."""
import json
import os
from pathlib import Path
import sys
import traceback


def run():
    log_dir = Path(os.environ.get('LOCALAPPDATA') or Path.home()) / 'SurfaceScanPlanner/logs'
    log_dir.mkdir(parents=True, exist_ok=True)
    if sys.stdout is None:
        sys.stdout = (log_dir / 'application.log').open('a', encoding='utf-8', buffering=1)
    if sys.stderr is None:
        sys.stderr = sys.stdout

    argv = list(sys.argv[1:])
    report = None
    if '--check-report' in argv:
        index = argv.index('--check-report')
        report = Path(argv[index + 1]).resolve()
        del argv[index:index + 2]
    try:
        from runtime_environment import configure_runtime
        configure_runtime()
        from app_bootstrap import main
        if '--smoke-test' in argv:
            if report is None:
                raise RuntimeError('--smoke-test requires --check-report PATH')
            code = smoke_gui(report)
        else:
            code = main(argv)
        if '--check' in argv:
            import numpy as np
            from i18n import tr
            from ui_theme import ASSET_ROOT
            if not np.allclose(np.linalg.solve(np.eye(3), np.ones(3)), np.ones(3)):
                raise RuntimeError('Bundled NumPy linear algebra failed')
            if not tr('app.title') or not (ASSET_ROOT / 'app_icon.svg').is_file():
                raise RuntimeError('Bundled translations or icons are missing')
        result = {'status': 'passed' if code == 0 else 'failed', 'exit_code': code}
    except Exception:
        traceback.print_exc()
        code = 1
        result = {'status': 'failed', 'exit_code': code, 'error': traceback.format_exc()}
    if report is not None:
        report.write_text(json.dumps(result, indent=2), encoding='utf-8')
    return code


def smoke_gui(report):
    """Exercise the actual frozen Qt/OCC viewer without entering its event loop."""
    from app_bootstrap import preflight
    preflight()
    import main as gui
    from ui_theme import ACTION_ICONS, load_icon
    gui.QtCore.QSettings.setPath(gui.QtCore.QSettings.IniFormat,
                                gui.QtCore.QSettings.UserScope, str(report.parent))
    gui.start_display = lambda: None
    gui.run()
    app = gui.QtWidgets.QApplication.instance()
    window = gui.get_main_window()
    app.processEvents()
    for name in set(ACTION_ICONS.values()) | {'app'}:
        image = load_icon(gui.QtGui, name).pixmap(32, 32).toImage()
        if image.isNull() or not any(image.pixelColor(x, y).alpha()
                                    for x in range(image.width()) for y in range(image.height())):
            raise RuntimeError('Icon failed to render: ' + name)
    gui.switch_to_chinese()
    app.processEvents()
    from OCC.Core.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
    box = BRepPrimAPI_MakeBox(100, 70, 35).Shape()
    gui.display.DisplayShape(box, color=Quantity_Color(0.3, 0.6, 0.9, Quantity_TOC_RGB))
    gui.display.FitAll()
    gui.display.Repaint()
    app.processEvents()
    if not gui.display.View.Dump(str(report.with_suffix('.viewport.png'))):
        raise RuntimeError('OCC viewport screenshot failed')
    if not window.grab().save(str(report.with_suffix('.png'))):
        raise RuntimeError('Qt window screenshot failed')
    gui._app_ready = False
    window.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(run())
