"""Exercise the real third-method UI, parameter dialog and saved rendering."""
import importlib
from pathlib import Path
import sys
import time
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from runtime_environment import configure_runtime
configure_runtime()
import main
from curvature_segmentation import recommend_curvature_config
from ui_panels import get_curvature_segment_params


def run():
    output = Path(sys.argv[2]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    main.QtCore.QSettings.setPath(main.QtCore.QSettings.IniFormat, main.QtCore.QSettings.UserScope, str(output))
    main.start_display = lambda: None
    main._confirm_discard_or_save = lambda: True
    messages = []
    main.show_topmost_message = lambda title, message, type="info": messages.append((type, message))
    main.run()
    main.switch_to_chinese()
    from ui_theme import ribbon_page
    ribbon_page("ribbon.path_planning")
    app = main.QtWidgets.QApplication.instance()
    window = main.get_main_window()
    window.show()
    QTest = importlib.import_module(main.QtCore.__name__.split(".")[0] + ".QtTest").QTest

    def capture_scene(name):
        viewport = output / (name + "_viewport.png")
        main.display.Repaint()
        app.processEvents()
        main.display.View.Dump(str(viewport))
        capture = window.grab()
        canvas = window.canva
        painter = main.QtGui.QPainter(capture)
        origin = canvas.mapTo(window, main.QtCore.QPoint(0, 0))
        painter.drawPixmap(main.QtCore.QRect(origin, canvas.size()), main.QtGui.QPixmap(str(viewport)))
        painter.end()
        assert capture.save(str(output / (name + ".png")))

    def wait():
        deadline = time.monotonic() + 120
        while main.task_runner.active_workers:
            app.processEvents()
            QTest.qWait(30)
            assert time.monotonic() < deadline, "Background segmentation timed out"
        app.processEvents()
        assert not [m for kind, m in messages if kind == "error"], messages

    assert "action.segment_curvature" in main._workspace_ui.actions
    main.import_model_from_path(sys.argv[1])
    wait()
    print("GUI import passed", flush=True)
    recommended = recommend_curvature_config(main.state.current_shape)
    callback_errors = []

    def inspect_dialog():
        try:
            dialog = app.activeModalWidget()
            details = dialog.findChild(main.QtWidgets.QWidget, "CurvatureDetails")
            checkbox = dialog.findChild(main.QtWidgets.QCheckBox, "ShowCurvatureDetails")
            mode = dialog.findChild(main.QtWidgets.QComboBox, "CurvatureMode")
            assert mode.currentData() == "target_count"
            dialog.findChild(main.QtWidgets.QSpinBox, "CurvatureTargetCount").setValue(25)
            dialog.findChild(main.QtWidgets.QCheckBox, "CurvatureExactCount").setChecked(True)
            assert not details.isVisible()
            dialog.grab().save(str(output / "parameters_collapsed.png"))
            checkbox.setChecked(True)
            app.processEvents()
            assert details.isVisible()
            dialog.grab().save(str(output / "parameters_expanded.png"))
            buttons = dialog.findChild(main.QtWidgets.QDialogButtonBox)
            buttons.button(main.QtWidgets.QDialogButtonBox.Ok).click()
        except BaseException as error:
            callback_errors.append(error)
            app.activeModalWidget().reject()

    main.QtCore.QTimer.singleShot(150, inspect_dialog)
    config = get_curvature_segment_params(recommended, parent=window)
    assert not callback_errors, callback_errors
    assert config is not None
    print("GUI parameter dialog passed", flush=True)
    with mock.patch.object(main, "get_curvature_segment_params", return_value=config):
        main._workspace_ui.actions["action.segment_curvature"].trigger()
    wait()
    print("GUI segmentation completed", flush=True)
    count = len(main.state.current_faces)
    assert count == 25 and main.state.last_segmentation_diagnostics["status"] == "complete"
    capture_scene("adaptive_regions")
    committed_faces = main.state.current_faces
    with mock.patch.object(main, "get_curvature_segment_params", return_value=config):
        main._workspace_ui.actions["action.segment_curvature"].trigger()
    progress = main.task_runner.active_progress_dialogs[-1]
    cancel_button = progress.findChild(main.QtWidgets.QPushButton)
    assert cancel_button is not None
    cancel_button.click()
    wait()
    assert main.state.current_faces is committed_faces, "Cancellation replaced the committed regions"
    print("GUI cancellation preserved the previous result", flush=True)
    # The full default candidate set is checked headlessly as well. Suppress
    # expensive thousands-of-axis redraws here while exercising the real action.
    with mock.patch.object(main, "_do_render"):
        main.generate_center_viewpoints()
        assert len(main.state.center_view_points) == count
        main.generate_candidate_viewpoints()
        assert len(main.state.view_points) == 7 * count
        main.filter_optimal_viewpoints()
        main.connect_sequentially()
    main.state.show_all_viewpoints = False
    main.state.show_optimal_viewpoints = False
    main.state.show_normal_lines = False
    main.state.show_face_centers = False
    main.state.show_planned_path = False
    archive = output / "ui_round_trip.swstation"
    main._save_workstation_to(str(archive))
    main.open_workstation_from_path(str(archive), confirm_changes=False)
    assert len(main.state.current_faces) == count
    assert main.state.last_segmentation_diagnostics["strategy"] == "curvature_adaptive"
    assert main.state.curvature_segmentation_parameters["target_region_count"] == 25
    assert main.state.curvature_segmentation_parameters["exact_count"] is True
    # Render the restored boundary layer with points; keep generated viewpoints
    # in state, but hide them to make the regions legible in the screenshot.
    main.state.show_all_viewpoints = False
    main.state.show_optimal_viewpoints = False
    main.state.show_normal_lines = False
    main.state.show_face_centers = False
    main.state.show_planned_path = False
    main._do_render()
    for _ in range(3):
        main._do_render(fit_all=False)
    capture_scene("restored_regions")
    print("GUI curvature workflow passed: {} regions, {} candidates".format(count, 7 * count))
    main.state.workstation_dirty = False
    window.close()


if __name__ == "__main__":
    run()
