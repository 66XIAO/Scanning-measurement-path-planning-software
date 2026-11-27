"""Unit and Qt integration tests for 3D CAD viewport background settings."""
import importlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock

from runtime_environment import configure_runtime, select_qt_binding
if "OCC" not in sys.modules:
    configure_runtime()

from ui_theme import apply_application_theme
from ui_workspace import WorkspaceUI
from viewport_background import (
    DARK_TRIEDRON_INK,
    DEFAULT_VIEWPORT_BACKGROUND,
    LIGHT_TRIEDRON_INK,
    apply_viewport_background,
    normalize_viewport_background,
    read_viewport_background,
    resolve_viewport_background,
    write_viewport_background,
)


class FakeSettings:
    def __init__(self):
        self.items = {}

    def value(self, key, default=None):
        return self.items.get(key, default)

    def setValue(self, key, value):
        self.items[key] = value

    def remove(self, key):
        prefix = key + "/"
        for existing in [k for k in self.items if k == key or k.startswith(prefix)]:
            del self.items[existing]


class ViewportBackgroundConfigTests(unittest.TestCase):
    def test_settings_round_trip_and_corrupted_fallback(self):
        settings = FakeSettings()
        saved = write_viewport_background(settings, {
            "preset": "custom_gradient",
            "solid_color": "#abc",
            "top_color": "#1a2b3c",
            "bottom_color": "#4d5e6f",
            "gradient_direction": "horizontal",
        })
        self.assertEqual(saved["solid_color"], "#AABBCC")
        self.assertEqual(saved["top_color"], "#1A2B3C")
        self.assertEqual(saved["bottom_color"], "#4D5E6F")
        self.assertEqual(read_viewport_background(settings), saved)

        settings.setValue("viewportBg/preset", "nonexistent_preset")
        self.assertEqual(read_viewport_background(settings), DEFAULT_VIEWPORT_BACKGROUND)

    def test_invalid_inputs_are_rejected(self):
        bad_cases = (
            "not-a-dict",
            {"preset": "unknown"},
            {"solid_color": "white"},
            {"top_color": "#12345"},
            {"bottom_color": "#GGGGGG"},
            {"gradient_direction": "radial"},
        )
        for bad in bad_cases:
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                normalize_viewport_background(bad)

    def test_presets_and_follow_theme_resolve_colors_and_triedron_contrast(self):
        white = resolve_viewport_background({"preset": "pure_white"})
        self.assertEqual(white["kind"], "solid")
        self.assertEqual(white["top_color"], "#FFFFFF")
        self.assertEqual(white["triedron_color"], DARK_TRIEDRON_INK)

        black = resolve_viewport_background({"preset": "pure_black"})
        self.assertEqual(black["kind"], "solid")
        self.assertEqual(black["top_color"], "#000000")
        self.assertEqual(black["triedron_color"], LIGHT_TRIEDRON_INK)

        follow_light = resolve_viewport_background(
            {"preset": "follow_theme"}, color_scheme="light")
        self.assertEqual(follow_light["kind"], "gradient")
        self.assertEqual(follow_light["triedron_color"], DARK_TRIEDRON_INK)

        follow_dark = resolve_viewport_background(
            {"preset": "follow_theme"}, color_scheme="dark")
        self.assertEqual(follow_dark["kind"], "gradient")
        self.assertEqual(follow_dark["top_color"], "#2A3540")
        self.assertEqual(follow_dark["bottom_color"], "#182026")
        self.assertEqual(follow_dark["triedron_color"], LIGHT_TRIEDRON_INK)

        follow_hc = resolve_viewport_background(
            {"preset": "follow_theme"}, color_scheme="high_contrast")
        self.assertEqual(follow_hc["kind"], "solid")
        self.assertEqual(follow_hc["top_color"], "#000000")
        self.assertEqual(follow_hc["triedron_color"], LIGHT_TRIEDRON_INK)

    def test_apply_viewport_background_switches_between_gradient_and_solid(self):
        view = mock.MagicMock()
        display = mock.MagicMock(View=view)

        grad = apply_viewport_background(display, {
            "preset": "custom_gradient",
            "top_color": "#112233",
            "bottom_color": "#445566",
            "gradient_direction": "horizontal",
        })
        self.assertEqual(grad["kind"], "gradient")
        self.assertEqual(view.SetBgGradientColors.call_count, 1)
        self.assertEqual(view.SetBgGradientColors.call_args[0][2], 1)
        view.Redraw.assert_called_once()

        view.reset_mock()
        solid = apply_viewport_background(display, {
            "preset": "custom_solid",
            "solid_color": "#FAFAFA",
        })
        self.assertEqual(solid["kind"], "solid")
        view.SetBgGradientStyle.assert_called_once_with(0, False)
        view.SetBackgroundColor.assert_called_once()
        view.Redraw.assert_called_once()

    def test_apply_viewport_background_tolerates_missing_viewer(self):
        resolved = apply_viewport_background(None, {"preset": "dark_slate"})
        self.assertEqual(resolved["top_color"], "#2A3540")
        resolved_obj = apply_viewport_background(object(), {"preset": "pure_white"})
        self.assertEqual(resolved_obj["top_color"], "#FFFFFF")


class ViewportBackgroundDialogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        name = select_qt_binding()
        cls.core = importlib.import_module(name + ".QtCore")
        cls.gui = importlib.import_module(name + ".QtGui")
        cls.widgets = importlib.import_module(name + ".QtWidgets")
        cls.app = cls.widgets.QApplication.instance() or cls.widgets.QApplication([])

    def setUp(self):
        self.addCleanup(self.app.setStyleSheet, self.app.styleSheet())
        self.addCleanup(self.app.setPalette, self.gui.QPalette(self.app.palette()))
        self.window = self.widgets.QDialog()
        self.addCleanup(self.window.close)

    def test_dialog_separates_interface_and_viewport_groups_with_cancel_and_accept(self):
        with tempfile.TemporaryDirectory() as directory:
            settings = self.core.QSettings(
                str(Path(directory) / "ui.ini"), self.core.QSettings.IniFormat)
            view = mock.MagicMock()
            display = mock.MagicMock(View=view)
            with mock.patch.object(self.core, "QSettings", return_value=settings):
                workspace = WorkspaceUI(
                    self.core, self.gui, self.widgets, self.window, display, {})
                apply_application_theme(
                    self.core, self.gui, self.widgets, self.window)

                # 1. Preview custom solid viewport color, then Cancel -> rolls back
                failures = []

                def preview_and_cancel():
                    dialog = self.app.activeModalWidget()
                    try:
                        self.assertIsNotNone(
                            dialog.findChild(self.widgets.QGroupBox, "InterfaceColorsGroup"))
                        self.assertIsNotNone(
                            dialog.findChild(self.widgets.QGroupBox, "ViewportColorsGroup"))
                        vp_combo = dialog.findChild(
                            self.widgets.QComboBox, "ViewportBgPreset")
                        vp_combo.setCurrentIndex(vp_combo.findData("custom_solid"))
                        top_edit = dialog.findChild(
                            self.widgets.QLineEdit, "ViewportBgTopColor")
                        top_edit.setText("#123456")
                        top_edit.editingFinished.emit()
                        self.assertTrue(view.SetBackgroundColor.called)
                        # Menu bar / interface window palette remains light!
                        self.assertEqual(
                            self.app.palette().window().color().name(), "#f3f5f7")
                        buttons = dialog.findChild(self.widgets.QDialogButtonBox)
                        buttons.button(self.widgets.QDialogButtonBox.Cancel).click()
                    except BaseException as exc:
                        failures.append(exc)
                        dialog.reject()

                self.core.QTimer.singleShot(25, preview_and_cancel)
                workspace.configure_colors()
                if failures:
                    raise failures[0]
                self.assertEqual(
                    read_viewport_background(settings), DEFAULT_VIEWPORT_BACKGROUND)

                # 2. Configure custom gradient and Accept -> persists independently of UI theme
                def configure_and_accept():
                    dialog = self.app.activeModalWidget()
                    try:
                        vp_combo = dialog.findChild(
                            self.widgets.QComboBox, "ViewportBgPreset")
                        vp_combo.setCurrentIndex(vp_combo.findData("custom_gradient"))
                        top_edit = dialog.findChild(
                            self.widgets.QLineEdit, "ViewportBgTopColor")
                        bottom_edit = dialog.findChild(
                            self.widgets.QLineEdit, "ViewportBgBottomColor")
                        direction_combo = dialog.findChild(
                            self.widgets.QComboBox, "ViewportBgDirection")
                        top_edit.setText("#203040")
                        top_edit.editingFinished.emit()
                        bottom_edit.setText("#101820")
                        bottom_edit.editingFinished.emit()
                        direction_combo.setCurrentIndex(
                            direction_combo.findData("diagonal"))
                        buttons = dialog.findChild(self.widgets.QDialogButtonBox)
                        buttons.button(self.widgets.QDialogButtonBox.Ok).click()
                    except BaseException as exc:
                        failures.append(exc)
                        dialog.reject()

                self.core.QTimer.singleShot(25, configure_and_accept)
                workspace.configure_colors()
                if failures:
                    raise failures[0]
                persisted = read_viewport_background(settings)
                self.assertEqual(persisted["preset"], "custom_gradient")
                self.assertEqual(persisted["top_color"], "#203040")
                self.assertEqual(persisted["bottom_color"], "#101820")
                self.assertEqual(persisted["gradient_direction"], "diagonal")
                self.assertEqual(settings.value("colorScheme"), "light")

    def test_invalid_viewport_color_restores_saved_background_and_interface_theme(self):
        with tempfile.TemporaryDirectory() as directory:
            settings = self.core.QSettings(
                str(Path(directory) / "ui.ini"), self.core.QSettings.IniFormat)
            settings.setValue("colorScheme", "light")
            original = write_viewport_background(settings, {
                "preset": "custom_solid", "solid_color": "#123456",
            })
            display = mock.MagicMock()

            def accept_invalid_gradient(dialog):
                interface = dialog.findChild(self.widgets.QComboBox, "InterfaceColorPreset")
                interface.setCurrentIndex(interface.findData("dark"))
                preset = dialog.findChild(self.widgets.QComboBox, "ViewportBgPreset")
                preset.setCurrentIndex(preset.findData("custom_gradient"))
                top = dialog.findChild(self.widgets.QLineEdit, "ViewportBgTopColor")
                top.setText("invalid")
                self.assertEqual(settings.value("colorScheme"), "dark")
                self.assertTrue(display.View.SetBgGradientColors.called)
                return self.widgets.QDialog.Accepted

            dialog_class = self.widgets.QDialog
            exec_name = "exec" if hasattr(dialog_class, "exec") else "exec_"
            with mock.patch.object(self.core, "QSettings", return_value=settings), \
                    mock.patch.object(dialog_class, exec_name, accept_invalid_gradient), \
                    mock.patch("viewport_background.apply_viewport_background",
                               wraps=apply_viewport_background) as render_background:
                workspace = WorkspaceUI(
                    self.core, self.gui, self.widgets, self.window, display, {})
                apply_application_theme(self.core, self.gui, self.widgets, self.window)
                original_palette = self.app.palette().window().color()
                with self.assertRaises(ValueError):
                    workspace.configure_colors()

                self.assertEqual(settings.value("colorScheme"), "light")
                self.assertEqual(self.app.palette().window().color(), original_palette)
                self.assertEqual(read_viewport_background(settings), original)
                render_background.assert_called_with(display, original, color_scheme="light")

    def test_export_import_and_reset_preserve_viewport_background(self):
        with tempfile.TemporaryDirectory() as directory:
            ini_path = Path(directory) / "ui.ini"
            export_path = Path(directory) / "prefs.json"
            settings = self.core.QSettings(
                str(ini_path), self.core.QSettings.IniFormat)
            view = mock.MagicMock()
            display = mock.MagicMock(View=view)
            with mock.patch.object(self.core, "QSettings", return_value=settings):
                workspace = WorkspaceUI(
                    self.core, self.gui, self.widgets, self.window, display, {})
                write_viewport_background(settings, {
                    "preset": "dark_slate",
                    "solid_color": "#FFFFFF",
                    "top_color": "#2A3540",
                    "bottom_color": "#182026",
                    "gradient_direction": "vertical",
                })
                with mock.patch.object(
                    self.widgets.QFileDialog, "getSaveFileName",
                    return_value=(str(export_path), "JSON (*.json)")
                ):
                    workspace.export_config()

                exported = json.loads(export_path.read_text(encoding="utf-8"))
                self.assertEqual(
                    exported["viewportBackground"]["preset"], "dark_slate")

                workspace.reset_config()
                self.assertEqual(
                    read_viewport_background(settings), DEFAULT_VIEWPORT_BACKGROUND)

                with mock.patch.object(
                    self.widgets.QFileDialog, "getOpenFileName",
                    return_value=(str(export_path), "JSON (*.json)")
                ), mock.patch.object(
                    self.widgets.QMessageBox, "question",
                    return_value=self.widgets.QMessageBox.Ok
                ):
                    workspace.import_config()
                self.assertEqual(
                    read_viewport_background(settings)["preset"], "dark_slate")


if __name__ == "__main__":
    unittest.main()
