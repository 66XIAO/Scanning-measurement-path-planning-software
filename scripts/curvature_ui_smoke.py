"""Exercise the real third-method UI, parameter dialog and saved rendering."""
import importlib
from dataclasses import replace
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
    target_count = int(sys.argv[3]) if len(sys.argv) > 3 else 25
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
            dialog.findChild(main.QtWidgets.QSpinBox, "CurvatureTargetCount").setValue(target_count)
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
    assert count == target_count and main.state.last_segmentation_diagnostics["status"] == "complete"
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
        wait()
        assert len(main.state.view_points) == 7 * count
        assert all(len(samples) == 9 for samples in main.state.face_viewpoint_samples)
        main.filter_optimal_viewpoints()
        assert len(main.state.optimal_viewpoints) == count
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
    assert main.state.curvature_segmentation_parameters["target_region_count"] == target_count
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

    from workstation_io import capture_workstation, save_workstation
    legacy_faces = [replace(patch, viewpoint_samples=None) for patch in main.state.current_faces]
    legacy = replace(main.state, current_faces=legacy_faces, surface_patches=legacy_faces,
                     viewpoint_batch_parameters=None, face_viewpoint_samples=[])
    legacy_path, manifest = save_workstation(output / "legacy_v2.swstation", capture_workstation(legacy))
    assert manifest["format_version"] == 2
    assert main.open_workstation_from_path(str(legacy_path), confirm_changes=False)
    previous = main.state.optimal_viewpoint_records
    main.filter_optimal_viewpoints()
    kind, error = messages.pop()
    assert kind == "error" and "重新分割" in error
    assert main.state.optimal_viewpoint_records is previous and len(previous) == count
    print("GUI legacy workspace preserved its results and requested resegmentation", flush=True)

    if len(sys.argv) > 4:
        main.import_model_from_path(sys.argv[4])
        wait()
    from OCC.Core.TopAbs import TopAbs_FACE, TopAbs_WIRE
    from OCC.Core.TopExp import TopExp_Explorer
    faces = TopExp_Explorer(main.state.current_shape, TopAbs_FACE)
    while faces.More():
        face = faces.Current()
        wires = TopExp_Explorer(face, TopAbs_WIRE)
        wires.Next()
        if wires.More():
            main.select_single_face()
            main.select_face_clicked([face], 0, 0)
            with mock.patch.object(main, "get_user_segment_params", return_value=(3, 3)):
                main.segment_faces()
            wait()
            assert main.state.last_segmentation_diagnostics["strategy"] == "mesh_grid"
            assert all(len(patch.viewpoint_samples) == 9 for patch in main.state.current_faces)
            main.generate_candidate_viewpoints()
            wait()
            main.filter_optimal_viewpoints()
            assert len(main.state.optimal_viewpoint_records) == len(main.state.current_faces)
            print("GUI mesh-grid workflow passed: {} regions".format(len(main.state.current_faces)), flush=True)
            break
        faces.Next()
    if len(sys.argv) > 4:
        assert faces.More(), "The mesh-grid smoke model must contain a trimmed face"
    main.state.workstation_dirty = False
    window.close()


if __name__ == "__main__":
    run()
