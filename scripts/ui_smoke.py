"""Visual smoke capture for the integrated command UI with a real CAD model."""
import csv
import os
import sys
import json
import importlib
import time
from unittest import mock
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

if len(sys.argv) > 3:
    os.environ["QT_SCALE_FACTOR"] = sys.argv[3]

from runtime_environment import configure_runtime
configure_runtime()
import main
from ui_theme import ACTION_ICONS, load_icon, set_ribbon_size
from ui_workspace import DOCK_LAYOUT_VERSION


def main_smoke():
    model = Path(sys.argv[1])
    output = Path(sys.argv[2])
    output.mkdir(parents=True, exist_ok=True)
    main.QtCore.QSettings.setDefaultFormat(main.QtCore.QSettings.IniFormat)
    main.QtCore.QSettings.setPath(
        main.QtCore.QSettings.IniFormat,
        main.QtCore.QSettings.UserScope, str(output.resolve()))
    main.start_display = lambda: None
    errors = []
    def show_message(title, message, type="info"):
        if type == "error":
            errors.append(str(message))
        return "yes" if type == "question" else None
    main.show_topmost_message = show_message
    # The smoke exercises scene transitions without interactive save prompts.
    main._confirm_discard_or_save = lambda: True
    main.run()
    app = main.QtWidgets.QApplication.instance()
    QTest = importlib.import_module(
        main.QtCore.__name__.split(".", 1)[0] + ".QtTest").QTest

    def wait_for_tasks(timeout=60.0):
        deadline = time.monotonic() + timeout
        while main.task_runner.active_workers:
            app.processEvents()
            if time.monotonic() >= deadline:
                raise AssertionError("Background GUI task did not complete")
            QTest.qWait(20)
        app.processEvents()
        assert not errors, errors

    window = main.get_main_window()
    window.show()
    app.processEvents()
    primary_toolbar = window.findChild(main.QtWidgets.QToolBar, "PrimaryWorkflowToolbar")
    assert primary_toolbar.isVisible()
    with mock.patch.object(main, "_show_ui_text") as show_diagnostics:
        main._show_diagnostics()
        assert "Qt: " + main.QtCore.qVersion() in show_diagnostics.call_args[0][1]
    for name in sorted(set(ACTION_ICONS.values()) | {"app"}):
        for size in (20, 28, 36, 56, 72):
            pixmap = load_icon(main.QtGui, name).pixmap(size, size)
            assert not pixmap.isNull(), "Icon did not render: " + name
            image = pixmap.toImage()
            assert any(image.pixelColor(x, y).alpha() > 0
                       for y in range(image.height())
                       for x in range(image.width())), "Icon is transparent: " + name
    main._workspace_ui.focus_layout()
    app.processEvents()
    main._workspace_ui.default_layout()
    app.processEvents()
    assert primary_toolbar.isVisible(), "Default layout hid the main Ribbon"
    scene = main._scene_tree
    view_cube = main._workspace_ui.view_cube
    assert view_cube.isVisible()
    assert scene.tree.header().isVisible()
    assert not scene.root.icon(0).isNull()
    assert not scene.visible_filter.icon().isNull()
    workflow = window.findChild(main.QtWidgets.QDockWidget, "WorkflowStatusDock")
    assert scene.dock.isVisible() and not workflow.isVisible()
    assert not scene.editor.dock.isVisible()
    # Simulate a legacy UI.ini state whose serialized toolbar visibility is off.
    old_layers = main.QtWidgets.QDockWidget("Legacy layers", window)
    old_layers.setObjectName("LayerControlDock")
    window.addDockWidget(main.QtCore.Qt.RightDockWidgetArea, old_layers)
    window.addDockWidget(main.QtCore.Qt.LeftDockWidgetArea, workflow)
    workflow.show()
    primary_toolbar.hide()
    hidden_layout = window.saveState()
    window.removeDockWidget(old_layers)
    old_layers.deleteLater()
    primary_toolbar.show()
    main._workspace_ui.settings.setValue("dockState", hidden_layout)
    main._workspace_ui.remember_default_layout()
    app.processEvents()
    assert primary_toolbar.isVisible(), "Restoring a saved layout hid the main Ribbon"
    assert scene.dock.isVisible() and not workflow.isVisible()
    # Closing with a hidden toolbar must not persist the unusable state.
    primary_toolbar.hide()
    main._workspace_ui.save_layout()
    assert primary_toolbar.isVisible()
    assert window.restoreState(main._workspace_ui.settings.value("dockState"), DOCK_LAYOUT_VERSION)
    app.processEvents()
    assert primary_toolbar.isVisible()
    # Named layouts created by older versions need the same recovery guard.
    main._workspace_ui.settings.setValue("layouts/legacy-hidden", hidden_layout)
    with mock.patch.object(main.QtWidgets.QInputDialog, "getItem",
                           return_value=("legacy-hidden", True)):
        main._workspace_ui.restore_named_layout()
    app.processEvents()
    assert primary_toolbar.isVisible()
    main._workspace_ui.default_layout()
    primary_toolbar.hide()
    main._workspace_ui.focus_layout()
    QTest.keyClick(window, main.QtCore.Qt.Key_0,
                   main.QtCore.Qt.ControlModifier | main.QtCore.Qt.ShiftModifier)
    app.processEvents()
    assert primary_toolbar.isVisible(), "Recovery shortcut did not restore the Ribbon"
    assert scene.dock.isVisible()
    ribbon = window.findChild(main.QtWidgets.QTabWidget, "CommandRibbon")
    collapse = ribbon.findChild(main.QtWidgets.QToolButton, "RibbonCollapse")
    collapse.click()
    assert ribbon.property("collapsed") is True
    main._workspace_ui.default_layout()
    app.processEvents()
    assert ribbon.property("collapsed") is False
    workflow = window.findChild(main.QtWidgets.QDockWidget, "WorkflowStatusDock")
    workflow.setFloating(True)
    main._workspace_ui.default_layout()
    app.processEvents()
    assert not workflow.isFloating()
    assert window.dockWidgetArea(workflow) == main.QtCore.Qt.BottomDockWidgetArea
    main._workspace_ui.settings.setValue("dockState", b"invalid-dock-state")
    main._workspace_ui.remember_default_layout()
    app.processEvents()
    assert primary_toolbar.isVisible() and not workflow.isVisible()
    assert scene.dock.isVisible()
    main.import_model_from_path(str(model))
    wait_for_tasks()
    assert main.state.current_shape is not None
    directions = {"front": (0, 1, 0), "right": (-1, 0, 0), "top": (0, 0, -1)}
    for name, expected in directions.items():
        face = view_cube.faces[name]
        assert view_cube.childAt(face.pos() + face.text_center) is face
        QTest.mouseClick(face, main.QtCore.Qt.LeftButton, pos=face.text_center)
        direction = main.display.View.Camera().Direction()
        assert all(abs(a - b) < 1e-6 for a, b in zip(direction.Coord(), expected)), name
        assert face.isChecked()
    main._workspace_ui.view("iso")
    assert not any(face.isChecked() for face in view_cube.faces.values())
    shape = main.state.current_shape
    assert ribbon is not None and ribbon.count() == 7
    assert window.menuBar().isHidden()
    assert len(window.findChildren(main.QtWidgets.QToolButton)) >= 30
    exposed = set()
    for button in ribbon.findChildren(main.QtWidgets.QToolButton):
        if button.defaultAction() is not None:
            exposed.add(button.defaultAction())
        if button.menu() is not None:
            exposed.update(button.menu().actions())
    menu_keys = {str(action.property("i18n_key")) for action in main._translated_actions}
    exposed_keys = {str(action.property("i18n_key")) for action in exposed}
    assert menu_keys <= exposed_keys
    assert {
        "action.new_workstation", "action.open_workstation",
        "action.save_workstation", "action.save_workstation_as",
        "action.create_operation_panel",
    } <= exposed_keys
    assert [ribbon.tabText(i) for i in range(7)] == [
        "File", "Path planning", "Collision detection",
        "Calibration and export", "View", "Settings", "Help"]
    for size_name in ("compact", "standard", "large"):
        set_ribbon_size(size_name)
        for language, switch in (("en", main.switch_to_english),
                                 ("zh", main.switch_to_chinese)):
            switch()
            window.resize(1366, 768)
            for index in range(7):
                ribbon.setCurrentIndex(index)
                app.processEvents()
                for button in ribbon.widget(index).findChildren(main.QtWidgets.QToolButton):
                    if button.defaultAction() is not None:
                        assert button.width() >= button.fontMetrics().horizontalAdvance(
                            button.text()) + 16, button.text()
                        assert button.height() >= button.minimumSizeHint().height(), (
                            size_name, language, button.text(), button.height(),
                            button.minimumSizeHint().height())
                window.grab().save(str(output / ("tab_{}_{}_{}.png".format(
                    size_name, language, index))))
    main.switch_to_english()
    for scheme in ("light", "dark", "high_contrast"):
        main._workspace_ui.settings.setValue("colorScheme", scheme)
        main.apply_application_theme(main.QtCore, main.QtGui, main.QtWidgets, window)
        app.processEvents()
        window.grab().save(str(output / ("scheme_" + scheme + ".png")))
    main._workspace_ui.settings.setValue("colorScheme", "light")
    main.apply_application_theme(main.QtCore, main.QtGui, main.QtWidgets, window)
    workflow = window.findChild(main.QtWidgets.QDockWidget, "WorkflowStatusDock")
    workflow.hide()
    app.processEvents()
    assert not workflow.isVisible()
    main._workspace_ui.actions["action.create_workflow_panel"].trigger()
    app.processEvents()
    assert workflow.isVisible()
    preferences_file = output / "preferences.json"
    with mock.patch.object(main.QtWidgets.QFileDialog, "getSaveFileName",
                           return_value=(str(preferences_file), "JSON (*.json)")):
        main._workspace_ui.export_config()
    exported = json.loads(preferences_file.read_text(encoding="utf-8"))
    assert exported["version"] == 1
    assert "recentWorkstations" not in exported and "model_source_path" not in exported
    main._workspace_ui.settings.setValue("favorites", [])
    with mock.patch.object(main.QtWidgets.QFileDialog, "getOpenFileName",
                           return_value=(str(preferences_file), "JSON (*.json)")), \
         mock.patch.object(main.QtWidgets.QMessageBox, "question",
                           return_value=main.QtWidgets.QMessageBox.Ok):
        main._workspace_ui.import_config()
    assert main._workspace_ui.favorites() == exported["favorites"]
    assert main.state.current_shape is shape
    invalid = output / "invalid-preferences.json"
    invalid.write_text(json.dumps({"version": 99, "favorites": []}), encoding="utf-8")
    with mock.patch.object(main.QtWidgets.QFileDialog, "getOpenFileName",
                           return_value=(str(invalid), "JSON (*.json)")):
        try:
            main._workspace_ui.import_config()
        except ValueError:
            pass
        else:
            raise AssertionError("Unsupported UI config version was accepted")
    assert main._workspace_ui.favorites() == exported["favorites"]
    for command in ("fit", "iso", "front", "back", "left", "right",
                    "top", "bottom", "orthographic", "perspective",
                    "wireframe", "shaded", "edges"):
        main._workspace_ui.view(command)
        main.display.View.Dump(str(output / ("view_command_" + command + ".png")))
    main._workspace_ui.view("iso")
    search = window.findChild(main.QtWidgets.QLineEdit, "CommandSearch")
    assert search is not None
    search.setText("segment")
    assert "segment" in search.text()
    search.clear()
    window.resize(700, 600)
    ribbon.setCurrentIndex(4)
    app.processEvents()
    assert ribbon.widget(4).horizontalScrollBar().maximum() > 0
    collapse = ribbon.findChild(main.QtWidgets.QToolButton, "RibbonCollapse")
    collapse.click()
    app.processEvents()
    assert ribbon.property("collapsed") == True
    collapse.click()
    app.processEvents()
    assert ribbon.property("collapsed") == False
    window.findChild(main.QtWidgets.QToolButton, "WorkflowCard_model").click()
    assert ribbon.currentIndex() == 0
    for size, width, height in (("standard", 1366, 768), ("large", 1920, 1080)):
        set_ribbon_size(size)
        stored_size = str(main.QtCore.QSettings(
            main.QtCore.QSettings.IniFormat, main.QtCore.QSettings.UserScope,
            "ScanningPathPlanner", "UI").value("ribbonSize"))
        assert stored_size == size
        window.showNormal()
        window.resize(width, height)
        app.processEvents()
        main.display.FitAll()
        main.display.Repaint()
        app.processEvents()
        viewport = output / ("viewport_" + size + ".png")
        main.display.View.Dump(str(viewport))
        image = output / ("ui_" + size + ".png")
        capture = window.grab()
        capture.save(str(output / ("ui_raw_" + size + ".png")))
        canvas = getattr(window, "canva", None)
        if canvas is not None:
            painter = main.QtGui.QPainter(capture)
            origin = canvas.mapTo(window, main.QtCore.QPoint(0, 0))
            painter.drawPixmap(main.QtCore.QRect(origin, canvas.size()),
                               main.QtGui.QPixmap(str(viewport)))
            painter.end()
        if not capture.save(str(image)):
            raise RuntimeError("Could not save " + str(image))
        print(image)
    ribbon.setCurrentIndex(4)
    app.processEvents()
    window.grab().save(str(output / "ui_view_controls.png"))
    ribbon.setCurrentIndex(0)
    main.switch_to_chinese()
    assert ribbon.tabText(0) == "文件"
    assert ribbon.tabText(6) == "帮助"
    app.processEvents()
    chinese_capture = window.grab()
    canvas = getattr(window, "canva", None)
    if canvas is not None:
        painter = main.QtGui.QPainter(chinese_capture)
        origin = canvas.mapTo(window, main.QtCore.QPoint(0, 0))
        painter.drawPixmap(main.QtCore.QRect(origin, canvas.size()),
                           main.QtGui.QPixmap(str(output / "viewport_large.png")))
        painter.end()
    chinese_capture.save(str(output / "ui_chinese.png"))
    main.switch_to_english()
    assert ribbon.tabText(0) == "File"
    from OCC.Core.TopExp import TopExp_Explorer
    from OCC.Core.TopAbs import TopAbs_FACE
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    assert faces.More()
    main.select_single_face()
    app.processEvents()
    # These calls go straight to OCC, whose coordinates are native-window
    # pixels, rather than Qt's possibly scaled logical widget coordinates.
    native_width, native_height = main.display.View.Window().Size()
    center = main.QtCore.QPoint(native_width // 2, native_height // 2)
    print("Native pick size: {}x{}; Qt canvas: {}x{}; DPR: {}".format(
        native_width, native_height, canvas.width(), canvas.height(),
        canvas.devicePixelRatioF()))
    main.display.Context.MoveTo(center.x(), center.y(), main.display.View, True)
    main.display.Select(center.x(), center.y())
    app.processEvents()
    assert main.state.selected_face is not None
    main.select_single_face()
    assert len(main.display._select_callbacks) == 1
    main.display.Context.MoveTo(center.x(), center.y(), main.display.View, True)
    main.display.Select(center.x(), center.y())
    app.processEvents()
    assert main.state.selected_face is not None
    assert not main._awaiting_face_selection
    assert main.state.selected_face_source_index >= 0
    native_selected_face = main.state.selected_face
    selected = output / "viewport_selected.png"
    main.display.View.Dump(str(selected))
    print(selected)
    main.state.selected_face = None
    main._do_render(fit_all=False)
    main.display.View.Dump(str(output / "viewport_unselected.png"))
    main.select_single_face()
    main.select_face_clicked([native_selected_face], 0, 0)
    u = int(sys.argv[4]) if len(sys.argv) > 4 else 2
    v = int(sys.argv[5]) if len(sys.argv) > 5 else 2
    main.get_user_segment_params = lambda **kwargs: (u, v)
    background_task_runner = main.run_background_task
    main.run_background_task = (
        lambda title, message, fn, on_success, on_error=None, **kwargs: on_success(fn()))
    main.segment_faces()
    assert main.state.current_faces and main.state.selected_face is None
    print("Smoke segmentation: {} patches".format(len(main.state.current_faces)))
    main.display.View.Dump(str(output / "viewport_segmented.png"))
    main.get_centers()
    main.generate_center_viewpoints()
    from local_frame_style import write_local_frame_style
    write_local_frame_style(main._workspace_ui.settings, {
        "face_center_size": 14.0,
        "center_view_size": 9.0,
        "candidate_view_size": 4.0,
        "labels_visible": False,
        "label_height": 14.0,
        "label_color": "#40C0FF",
        "label_font": "Arial",
    })
    main._do_render(fit_all=False)
    frames = main.state.coordinate_systems
    assert len(frames) == 2 * len(main.state.current_faces), len(frames)
    assert all(frame.Size() == 14.0 for frame in frames[:len(main.state.current_faces)])
    assert all(frame.Size() == 9.0 for frame in frames[len(main.state.current_faces):])
    assert all(not frame.Attributes().DatumAspect().ToDrawLabels() for frame in frames)
    assert all(frame.Attributes().DatumAspect().TextAspect().Height() == 14.0
               for frame in frames)
    main.display.View.Dump(str(output / "viewport_local_frames_no_labels.png"))
    main.generate_candidate_viewpoints()
    candidate_count = max(0, len(main.state.view_points) - len(main.state.face_centers))
    assert candidate_count > 0
    assert len(main.state.coordinate_systems) == 2 * len(main.state.face_centers) + candidate_count
    assert all(frame.Size() == 4.0 for frame in main.state.coordinate_systems[-candidate_count:])

    def edit_viewpoint_dialog(save):
        dialog = app.activeModalWidget()
        assert dialog.objectName() == "ViewpointParametersDialog"
        dialog.findChild(main.QtWidgets.QSpinBox, "TiltedViewpointCount").setValue(4)
        dialog.findChild(main.QtWidgets.QDoubleSpinBox, "ViewpointZenith").setValue(18)
        dialog.findChild(main.QtWidgets.QDoubleSpinBox, "ViewpointAzimuthStart").setValue(45)
        buttons = dialog.findChild(main.QtWidgets.QDialogButtonBox)
        roles = main.QtWidgets.QDialogButtonBox
        buttons.button(roles.Save if save else roles.Cancel).click()

    old_parameters = main.state.viewpoint_parameters
    main.QtCore.QTimer.singleShot(0, lambda: edit_viewpoint_dialog(False))
    main._workspace_ui.actions["action.configure_viewpoints"].trigger()
    assert main.state.viewpoint_parameters == old_parameters
    main.QtCore.QTimer.singleShot(0, lambda: edit_viewpoint_dialog(True))
    main._workspace_ui.actions["action.configure_viewpoints"].trigger()
    assert main.state.viewpoint_parameters.num_candidates == 4
    assert main.state.viewpoint_batch_parameters == old_parameters

    from threading import Event
    let_worker_finish = Event()
    original_batch = main._make_viewpoint_batch
    committed = main.state.viewpoint_records

    def held_batch(*args):
        assert let_worker_finish.wait(5)
        return original_batch(*args)

    with mock.patch.object(main, "run_background_task", background_task_runner), \
            mock.patch.object(main, "_make_viewpoint_batch", side_effect=held_batch):
        main._workspace_ui.actions["action.generate_candidate_viewpoints"].trigger()
        dialog = main.task_runner.active_progress_dialogs[-1]
        dialog.findChild(main.QtWidgets.QPushButton).click()
        let_worker_finish.set()
        wait_for_tasks()
    assert main.state.viewpoint_records is committed
    with mock.patch.object(main, "run_background_task", background_task_runner):
        main._workspace_ui.actions["action.generate_candidate_viewpoints"].trigger()
        wait_for_tasks()
    assert len(main.state.viewpoint_records) == 5 * len(main.state.current_faces)

    import numpy as np
    inspector = scene.frames
    inspector.set_frame("A", ("face", 0))
    inspector.set_frame("B", ("candidate", 0, 0))
    matrix = inspector.result.copy()
    np.testing.assert_allclose(matrix[:3, 3], [0, 0, 300], atol=1e-8)
    np.testing.assert_allclose(matrix[:3, :3], np.diag([1, -1, -1]), atol=1e-8)
    inspector.swap.click()
    np.testing.assert_allclose(matrix @ inspector.result, np.eye(4), atol=1e-8)
    inspector.swap.click()
    assert scene.frame_items[("face", 0)].text(0).startswith("[A]")
    assert scene.frame_items[("candidate", 0, 0)].text(0).startswith("[B]")
    item = scene.frame_items[("candidate", 0, 0)]
    scene.layers["face_centers"].setExpanded(True)
    scene.layers["all_viewpoints"].setExpanded(True)
    item.parent().setExpanded(True)
    scene.tree.setCurrentItem(item)
    scene._inspect(item)
    inspector.show_samples.setChecked(True)
    app.processEvents()
    assert inspector.ranking.topLevelItemCount() == 5 and inspector.details.rowCount() == 9
    assert len(main._viewpoint_overlay.objects) == 13
    from ui_theme import ribbon_page
    main.switch_to_chinese()
    ribbon_page("ribbon.settings")
    app.processEvents()
    assert scene.tree.currentItem() is scene.frame_items[("candidate", 0, 0)]
    assert scene.tree.currentItem().parent().isExpanded()
    assert any(group.title() == "扫描规划" for group in window.findChildren(main.QtWidgets.QGroupBox))
    canvas = window.canva
    viewport_path = output / "native_viewpoint_inspection.png"
    assert main.display.View.Dump(str(viewport_path))
    capture = window.grab()
    painter = main.QtGui.QPainter(capture)
    painter.drawPixmap(main.QtCore.QRect(canvas.mapTo(window, main.QtCore.QPoint()), canvas.size()),
                       main.QtGui.QPixmap(str(viewport_path)))
    painter.drawPixmap(view_cube.mapTo(window, main.QtCore.QPoint()), view_cube.grab())
    painter.end()
    assert capture.save(str(output / "viewpoint_inspection.png"))
    inspector.score_dock.hide()
    inspector.pose_dock.hide()
    main.switch_to_english()

    def edit_local_frame_dialog():
        dialog = app.activeModalWidget()
        assert dialog is not None
        spins = dialog.findChildren(main.QtWidgets.QDoubleSpinBox)
        spins[0].setValue(12.0)
        dialog.findChild(main.QtWidgets.QCheckBox).setChecked(True)
        box = dialog.findChild(main.QtWidgets.QDialogButtonBox)
        box.button(main.QtWidgets.QDialogButtonBox.Ok).click()
    main.QtCore.QTimer.singleShot(0, edit_local_frame_dialog)
    main._workspace_ui.configure_local_frames(lambda: main._do_render(fit_all=False))
    assert main.state.coordinate_systems[0].Size() == 12.0
    assert main.state.coordinate_systems[0].Attributes().DatumAspect().ToDrawLabels()
    main.filter_optimal_viewpoints()
    assert len(main.state.face_centers) == len(main.state.current_faces)
    assert len(main.state.optimal_viewpoints) == len(main.state.current_faces)

    from pose_transform import parse_extrinsic_config
    mapping = parse_extrinsic_config({
        "schema_version": "1.1", "config_id": "VIEWPOINT_UI_SMOKE", "calibration_status": "validated",
        "mapping_mode": "separate_tool_frame", "source_pose_frame": "scanner", "command_pose_frame": "tool",
        "length_unit": "mm", "quaternion_order": "wxyz", "T_tool_scanner": np.eye(4).tolist(),
        "T_base_workpiece": np.eye(4).tolist(), "T_flange_tool": np.eye(4).tolist(),
        "T_station_robot_base": np.eye(4).tolist(), "T_station_reference_frame": np.eye(4).tolist(),
    })
    main.connect_sequentially()
    bad_index = main.state.optimal_path[0]
    bad = main.state.optimal_viewpoint_records[bad_index]
    replacement = next(record for record in reversed(main.state.viewpoint_records)
                       if record.face_index == bad.face_index and record.candidate_index != bad.candidate_index)
    def reachability_fixture(records, metadata, **_):
        points = []
        for source in metadata["source_pose_records"]:
            reachable = source["optimal_index"] != bad_index or source["global_index"] == replacement.global_index
            points.append({"index": source["index"], "reachable": reachable})
        failures = sum(not point["reachable"] for point in points)
        return {"points": points, "unreachable_count": failures, "all_reachable": failures == 0}
    with mock.patch.object(main.state, "extrinsic_config", mapping), \
            mock.patch.object(main, "analyze_robodk_reachability", side_effect=reachability_fixture), \
            mock.patch.object(main, "show_topmost_message", side_effect=lambda title, message, type="info": (
                "no" if type == "question" else show_message(title, message, type))), \
            mock.patch.object(main, "run_background_task", background_task_runner):
        main.repair_ur10_reachability_failures()
        wait_for_tasks()
    assert main.state.optimal_viewpoint_records[bad_index] is replacement
    assert main.state.last_reachability_report["all_reachable"]
    main.filter_optimal_viewpoints()
    # Exercise the real ABC callback/worker/result path with a bounded smoke
    # budget, then include the resulting path in the workstation round trip.
    from dataclasses import replace
    from planning import build_distance_matrix, calculate_path_length
    abc_config = replace(main.DEFAULT_ABC_CONFIG, food_number=6,
                         maximum_evaluation=120, show_progress=False,
                         vis_save_dir=str(output / "abc_plots"))
    with mock.patch.object(main, "DEFAULT_ABC_CONFIG", abc_config), \
            mock.patch.object(main, "run_abc_solver", side_effect=lambda points, **kwargs: (
                importlib.import_module("planning").run_abc_solver(points, abc_config, **kwargs))), \
            mock.patch.object(main, "run_background_task", background_task_runner):
        main.solve_with_abc_algorithm()
        wait_for_tasks()
    assert main.state.last_path_algorithm == "abc"
    assert sorted(main.state.optimal_path) == list(range(len(main.state.optimal_viewpoints)))
    geometric_length = calculate_path_length(
        main.state.optimal_path, build_distance_matrix(main.state.optimal_viewpoints))
    assert np.isclose(main.state.last_path_length, geometric_length)
    assert main.state.optimal_path_objects
    main.display.Repaint()
    app.processEvents()
    main.display.View.Dump(str(output / "viewport_abc.png"))
    editor = scene.editor
    edited_index = main.state.optimal_path[0]
    tree_item = scene.points[edited_index]
    camera_before = main._capture_view_state()
    scene.search.setText("P001")
    assert not tree_item.isHidden()
    assert sum(not item.isHidden() for item in scene.points.values()) == 1
    scene.search.clear()
    scene.tree.setCurrentItem(tree_item)
    assert main._point_overlay.objects
    assert main._capture_view_state() == camera_before
    other = main.state.optimal_path[1]
    other_rect = scene.tree.visualItemRect(scene.points[other])
    eye_x = scene.tree.header().sectionViewportPosition(1) + 14
    eye = main.QtCore.QPoint(eye_x, other_rect.center().y())
    QTest.mouseClick(scene.tree.viewport(), main.QtCore.Qt.LeftButton, pos=eye)
    assert other in main.state.hidden_path_points and scene.selected == edited_index
    scene.visible_filter.click()
    assert scene.points[other].isHidden()
    scene.visible_filter.click()
    QTest.mouseClick(scene.tree.viewport(), main.QtCore.Qt.LeftButton, pos=eye)
    assert other not in main.state.hidden_path_points and scene.selected == edited_index
    assert main._capture_view_state() == camera_before
    scene._inspect(tree_item)
    app.processEvents()
    assert editor.dock.isVisible() and not editor.dock.isFloating()
    _, original_pose = main.state.optimal_viewpoints_with_pose[edited_index]
    previous_point = main.state.optimal_viewpoints[edited_index]
    editor.fields[0].stepUp()
    assert editor.draft() is not None, (editor.message.text(), editor.baseline)
    deadline = time.monotonic() + 2
    while editor.timer.isActive() and time.monotonic() < deadline:
        QTest.qWait(20)
    assert len(main._point_overlay.objects) == 3, (
        len(main._point_overlay.objects), editor.draft(), editor.dock.isVisible())
    assert main.state.optimal_viewpoints[edited_index] is previous_point
    editor.reset_button.click()
    assert not editor.dirty() and len(main._point_overlay.objects) == 1
    editor.fields[0].stepUp()

    def draft_choice(role):
        def choose():
            box = app.activeModalWidget()
            for button in box.buttons():
                if box.buttonRole(button) == role:
                    button.click()
                    return
        main.QtCore.QTimer.singleShot(0, choose)

    draft_choice(main.QtWidgets.QMessageBox.RejectRole)
    scene.tree.setCurrentItem(scene.points[other])
    assert scene.selected == edited_index and scene.tree.currentItem() is tree_item
    assert editor.dirty()
    draft_choice(main.QtWidgets.QMessageBox.DestructiveRole)
    assert editor.dock.close() and not editor.dirty()
    assert main.state.optimal_viewpoints[edited_index] is previous_point
    scene._inspect(tree_item)
    editor.fields[0].stepUp()
    editor.apply_button.click()
    assert not editor.dirty(), editor.message.text()
    edited_position = main.state.optimal_viewpoints[edited_index].X()
    assert abs(edited_position - previous_point.X() - 0.1) < 0.001
    assert main.state.optimal_viewpoints_with_pose[edited_index][1] == original_pose
    assert main.state.optimal_viewpoint_records[edited_index].kind == "manual"
    scene._inspect(tree_item, floating=True)
    assert editor.dock.isFloating()
    scene._inspect(tree_item)
    assert not editor.dock.isFloating()
    main._set_path_point_visibility(edited_index, False)
    assert not main._point_overlay.objects and main.state.optimal_path_objects
    main.toggle_optimal_viewpoints()
    assert not main.state.show_optimal_viewpoints
    main.toggle_optimal_viewpoints()
    assert edited_index in main.state.hidden_path_points
    main._set_path_point_visibility(edited_index, True)
    workflow.hide()
    main.toggle_all_viewpoints()
    main.toggle_normal_lines()
    main.toggle_face_centers()
    set_ribbon_size("standard")
    ribbon.setCurrentIndex(1)
    window.resize(1366, 768)
    app.processEvents()
    assert view_cube.x() + view_cube.width() == canvas.width() - 12
    assert view_cube.y() + view_cube.height() == canvas.height() - 12
    assert not scene.points[edited_index].icon(0).isNull()
    for field in editor.fields:
        line = field.lineEdit()
        assert line.width() >= line.fontMetrics().horizontalAdvance(field.text()) + 4, (
            line.width(), field.text())

    def capture_scene(name):
        frame = window.grab()
        viewport = output / (name + "_viewport.png")
        assert main.display.View.Dump(str(viewport))
        painter = main.QtGui.QPainter(frame)
        try:
            painter.drawPixmap(main.QtCore.QRect(canvas.mapTo(window, main.QtCore.QPoint()), canvas.size()),
                               main.QtGui.QPixmap(str(viewport)))
            cube_origin = view_cube.mapTo(window, main.QtCore.QPoint())
            painter.setClipRegion(view_cube.mask().translated(cube_origin))
            painter.drawPixmap(cube_origin, view_cube.grab())
        finally:
            painter.end()
        assert frame.save(str(output / (name + ".png")))

    main.switch_to_chinese()
    assert scene.dock.windowTitle() == "场景树"
    assert scene.tree.headerItem().text(1) == "可见"
    assert scene.layers["all_viewpoints"].text(0) == "候选视点"
    assert scene.layers["obb_boxes"].text(0) == "包围盒"
    assert view_cube.faces["top"].text() == "上"
    assert editor.dock.windowTitle() == "路径点 P001"
    editor.fields[5].stepUp()
    QTest.qWait(80)
    assert editor.apply_button.isEnabled()
    capture_scene("scene_tree_pose_zh")
    main.switch_to_english()
    assert view_cube.faces["front"].text() == "Front"
    capture_scene("scene_tree_pose_en")
    editor.reset()
    main._set_path_point_visibility(edited_index, False)
    original_order = main.state.optimal_path[:]
    original_length = main.state.last_path_length
    original_points = main.state.optimal_viewpoints_with_pose[:]
    original_records = main.state.optimal_viewpoint_records[:]
    records, metadata = main._ordered_pose_records()
    main.state.speed_plan_result = main.plan_speed_profile(records)
    main.state.last_reachability_report["path_signature"] = metadata["path_signature"]
    main.state.last_robodk_import["program"] = "Earlier path"
    editor.fields[0].stepUp()
    draft = editor.draft()
    assert draft is not None
    reverse_action = scene.reverse_path_action
    reverse_button = next(button for button in ribbon.widget(1).findChildren(main.QtWidgets.QToolButton)
                          if button.defaultAction() is reverse_action)
    assert main.tr("ribbon.group.path") == reverse_button.parentWidget().title()
    reverse_button.click()
    assert main.state.optimal_path == original_order[::-1]
    assert main.state.last_path_length == original_length
    assert all(current is previous for current, previous in
               zip(main.state.optimal_viewpoints_with_pose, original_points))
    assert all(current is previous for current, previous in
               zip(main.state.optimal_viewpoint_records, original_records))
    assert main.state.hidden_path_points == {edited_index}
    assert main.state.speed_plan_result is None
    assert not main.state.last_reachability_report and not main.state.last_robodk_import
    assert scene.selected == edited_index and editor.draft() == draft
    assert editor.label == "P{:03d}".format(len(original_order))
    editor.reset()

    reversed_csv = output / "reversed-path.csv"
    with mock.patch.object(main.QtWidgets.QFileDialog, "getSaveFileName",
                           return_value=(str(reversed_csv), "")):
        main.export_path_to_csv()
    with reversed_csv.open(newline="") as stream:
        rows = list(csv.reader(stream))[1:]
    assert [int(row[0]) for row in rows] == list(range(1, len(original_order) + 1))
    assert [tuple(map(float, row[1:4])) for row in rows] == [
        tuple(original_points[index][0].Coord()) for index in reversed(original_order)]
    with mock.patch.object(main.state, "extrinsic_config", mapping), \
            mock.patch.object(main, "get_robodk_import_settings", return_value={"replace": False}), \
            mock.patch.object(main, "run_background_task", side_effect=lambda _title, _status, work, *_: work()), \
            mock.patch.object(main, "import_planned_path") as import_path:
        main.import_planned_path_to_robodk()
        import_path.assert_called_once()
        command_poses, pose_metadata = import_path.call_args.args
    assert [record["optimal_index"] for record in pose_metadata["source_pose_records"]] == original_order[::-1]
    assert [pose["index"] for pose in command_poses] == list(range(1, len(original_order) + 1))

    saved_abc_path = list(main.state.optimal_path)
    saved_abc_length = main.state.last_path_length
    print("ABC GUI worker: {} points, length {:.6f} mm".format(
        len(saved_abc_path), saved_abc_length))
    archive = output / "smoke.swstation"
    assert main._save_workstation_to(str(archive))
    assert not main.state.workstation_dirty
    patch_count = len(main.state.current_faces)
    # Clearing an armed selection must also cancel its pending callback state.
    main.select_single_face()
    assert main._awaiting_face_selection
    assert main.new_workstation()
    assert main.state.current_shape is None and not main._awaiting_face_selection
    assert main.open_dropped_file(str(archive))
    assert len(main.state.current_faces) == patch_count
    assert main.state.viewpoint_batch_parameters.num_candidates == 4
    assert len(main.state.face_viewpoint_samples) == patch_count
    assert scene.frames.keys() == (None, None)
    assert len(main.state.optimal_viewpoints) == patch_count
    assert main.state.last_path_algorithm == "abc"
    assert main.state.optimal_path == saved_abc_path
    assert np.isclose(main.state.last_path_length, saved_abc_length)
    assert main.state.hidden_path_points == {edited_index}
    assert main.state.optimal_viewpoints[edited_index].X() == edited_position
    assert main.state.optimal_viewpoint_records[edited_index].kind == "manual"

    def choose_reverse(menu, _location):
        assert menu.actions() == [reverse_action]
        reverse_action.trigger()

    path_layer = scene.layers["planned_path"]
    scene.tree.scrollToItem(path_layer)
    with mock.patch("ui_scene._exec", side_effect=choose_reverse) as run_path_menu:
        scene.tree.customContextMenuRequested.emit(scene.tree.visualItemRect(path_layer).center())
    run_path_menu.assert_called_once()
    assert main.state.optimal_path == original_order
    saved_abc_path = original_order

    with mock.patch.object(main, "solve_greedy_open_path", side_effect=ValueError("test failure")):
        main.solve_with_greedy_algorithm()
    assert errors.pop().endswith("test failure")
    assert main.state.optimal_path == saved_abc_path
    assert main.state.last_path_algorithm == "abc"

    def cancel_replan(title, message, work, success, failure, cancel_event):
        cancel_event.set()
        success(None)

    with mock.patch.object(main, "run_background_task", side_effect=cancel_replan):
        main.solve_with_abc_algorithm()
    assert main.state.optimal_path == saved_abc_path
    scene.tree.setCurrentItem(scene.points[edited_index])
    main.solve_with_greedy_algorithm()
    assert main.state.optimal_viewpoints[edited_index].X() == edited_position
    assert main.state.hidden_path_points == {edited_index}
    assert scene.selected == edited_index and scene.tree.currentItem() is scene.points[edited_index]
    from export_utils import write_path_pose_csv
    export_path = output / "edited-path.csv"
    write_path_pose_csv(export_path, main.state.optimal_viewpoints_with_pose, main.state.optimal_path)
    with export_path.open(newline="") as handle:
        rows = list(csv.reader(handle))
    assert float(rows[main.state.optimal_path.index(edited_index) + 1][1]) == edited_position
    main.display.Repaint()
    app.processEvents()
    main.display.View.Dump(str(output / "viewport_abc_reopened.png"))
    assert not main._awaiting_face_selection
    assert main.state.model_source_path == str(model.resolve())
    assert len(main.display._select_callbacks) == 1
    main.create_operation_panel_ui()
    app.processEvents()
    from ui_panels import _clear_operation_display
    history_count = len(main.state.operation_history)
    _clear_operation_display()
    assert len(main.state.operation_history) == history_count
    main.update_operation_panel(main.state)
    window.grab().save(str(output / "ui_workstation.png"))
    main.clear_model()
    assert main.state.current_shape is None and main.state.selected_face is None
    main.display.View.Dump(str(output / "viewport_cleared.png"))
    assert not errors, errors
    print("Smoke passed: layout, native selection, segmentation, scoring, relative pose, candidate settings and cancellation, same-face repair, ABC and workstation round trip")
    main._app_ready = False
    window.close()


if __name__ == "__main__":
    main_smoke()
