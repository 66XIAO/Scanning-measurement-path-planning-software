"""Qt rendering regressions for application themes and split popup windows."""
import importlib
from pathlib import Path
import tempfile
import types
import unittest
from unittest import mock

from runtime_environment import select_qt_binding
from ui_theme import _contrast, apply_application_theme
from ui_workspace import WorkspaceUI


class UIThemeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        name = select_qt_binding()
        cls.core = importlib.import_module(name + ".QtCore")
        cls.gui = importlib.import_module(name + ".QtGui")
        cls.widgets = importlib.import_module(name + ".QtWidgets")
        cls.qt_test = importlib.import_module(name + ".QtTest").QTest
        cls.app = cls.widgets.QApplication.instance() or cls.widgets.QApplication([])

    def setUp(self):
        self.addCleanup(self.app.setStyleSheet, self.app.styleSheet())
        self.addCleanup(self.app.setPalette, self.gui.QPalette(self.app.palette()))
        self.addCleanup(self.app.setFont, self.gui.QFont(self.app.font()))
        effect = self.core.Qt.UI_AnimateCombo
        self.addCleanup(self.app.setEffectEnabled, effect, self.app.isEffectEnabled(effect))
        self.app.setEffectEnabled(effect, False)
        self.window = self.widgets.QDialog()
        self.addCleanup(self.window.close)

    def apply(self, scheme, **overrides):
        values = dict(overrides, colorScheme=scheme)
        settings = types.SimpleNamespace(value=values.get)
        with mock.patch.object(self.core, "QSettings", return_value=settings):
            apply_application_theme(self.core, self.gui, self.widgets, self.window)
        self.app.processEvents()

    def viewport_image(self, view):
        frame = view.viewport().grab()
        return frame.toImage(), frame.devicePixelRatio()

    def assert_row_readable(self, view, rect, background):
        pixels, scale = self.viewport_image(view)
        sampled_background = pixels.pixelColor(int((rect.right() - 10) * scale), int(rect.center().y() * scale))
        expected = self.gui.QColor(background)
        # Fusion may add a slight light-to-dark gradient to the selection.
        difference = max(abs(first - second) for first, second in
                         zip(sampled_background.getRgb()[:3], expected.getRgb()[:3]))
        self.assertLessEqual(difference, 24, (sampled_background.name(), background))
        # Sample glyph pixels rather than checking the palette alone. The old
        # Qt popup read its fill and text from different roles when painting.
        ink = max(_contrast(pixels.pixelColor(x, y), sampled_background)
                  for x in range(int((rect.left() + 3) * scale), int((rect.left() + 90) * scale))
                  for y in range(int((rect.top() + 2) * scale), int((rect.bottom() - 1) * scale)))
        self.assertGreaterEqual(ink, 3)

    def test_combobox_draws_both_rows_with_the_application_theme(self):
        combo = self.widgets.QComboBox()
        combo.addItems(["Current theme", "Another theme", "Third theme"])
        layout = self.widgets.QVBoxLayout(self.window)
        layout.addWidget(combo)
        self.window.resize(300, 80)
        self.window.show()
        for scheme, normal, selected in (("light", "#ffffff", "#9acce8"),
                                         ("dark", "#29333c", "#3774a0"),
                                         ("high_contrast", "#000000", "#ffff00")):
            with self.subTest(scheme=scheme):
                # Simulate the system palette having the opposite brightness.
                system = self.gui.QPalette()
                color = self.gui.QColor("#222222" if scheme == "light" else "#ffffff")
                system.setColor(self.gui.QPalette.Window, color)
                system.setColor(self.gui.QPalette.Base, color)
                self.app.setPalette(system)
                self.apply(scheme)
                combo.setCurrentIndex(0)
                combo.showPopup()
                self.app.processEvents()
                view = combo.view()
                try:
                    self.assertTrue(view.isVisible())
                    self.assert_row_readable(view, view.visualRect(combo.model().index(0, 0)), selected)
                    row = view.visualRect(combo.model().index(1, 0))
                    self.assert_row_readable(view, row, normal)
                    self.qt_test.mouseClick(view.viewport(), self.core.Qt.LeftButton, pos=row.center())
                    self.assertEqual(combo.currentIndex(), 1)
                finally:
                    combo.hidePopup()

    def test_high_contrast_editor_and_alternating_rows_survive_custom_colors(self):
        editor = self.widgets.QPlainTextEdit("Help text remains readable")
        editor.setReadOnly(True)
        history = self.widgets.QListWidget()
        history.setAlternatingRowColors(True)
        history.addItems(["Selected record", "Alternating record"])
        layout = self.widgets.QVBoxLayout(self.window)
        layout.addWidget(editor)
        layout.addWidget(history)
        self.window.resize(420, 220)
        self.window.show()
        self.apply("light")
        self.apply("high_contrast", surfaceColor="#F5E8D0", textColor="#243442", accentColor="#00589B")
        history.setCurrentRow(0)
        self.app.processEvents()
        palette = self.app.palette()
        self.assertEqual(palette.window().color().name(), "#f5e8d0")
        self.assertEqual(palette.windowText().color().name(), "#243442")
        body, scale = self.viewport_image(editor)
        self.assertEqual(body.pixelColor(body.width() - 10, 12).name(), "#000000")
        self.assertTrue(any(body.pixelColor(x, y).lightness() > 155
                            for x in range(int(8 * scale), int(140 * scale))
                            for y in range(int(5 * scale), int(23 * scale))))
        self.assert_row_readable(history, history.visualItemRect(history.item(0)), "#ffff00")
        self.assert_row_readable(history, history.visualItemRect(history.item(1)), "#121212")

    def test_preview_restores_theme_on_cancel_and_keeps_it_on_accept(self):
        with tempfile.TemporaryDirectory() as directory:
            settings = self.core.QSettings(str(Path(directory) / "ui.ini"), self.core.QSettings.IniFormat)
            settings.setValue("colorScheme", "light")
            with mock.patch.object(self.core, "QSettings", return_value=settings):
                workspace = WorkspaceUI(self.core, self.gui, self.widgets, self.window, None, {})
                apply_application_theme(self.core, self.gui, self.widgets, self.window)
                self.window.show()
                for button in (self.widgets.QDialogButtonBox.Cancel, self.widgets.QDialogButtonBox.Ok):
                    failures = []

                    def choose_preset():
                        dialog = self.app.activeModalWidget()
                        try:
                            combo = dialog.findChild(self.widgets.QComboBox)
                            combo.setCurrentIndex(combo.findData("dark"))
                            self.assertEqual(self.app.palette().base().color().name(), "#29333c")
                            dialog.findChild(self.widgets.QDialogButtonBox).button(button).click()
                        except BaseException as error:
                            failures.append(error)
                            dialog.reject()

                    self.core.QTimer.singleShot(25, choose_preset)
                    workspace.configure_colors()
                    if failures:
                        raise failures[0]
                    keeps_preview = button == self.widgets.QDialogButtonBox.Ok
                    self.assertEqual(settings.value("colorScheme"), "dark" if keeps_preview else "light")
                    self.assertEqual(self.app.palette().base().color().name(),
                                     "#29333c" if keeps_preview else "#ffffff")


if __name__ == "__main__":
    unittest.main()
