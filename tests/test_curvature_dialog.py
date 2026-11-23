"""Real Qt dialog behavior and compatibility with saved threshold settings."""
from dataclasses import asdict
import unittest

from runtime_environment import select_qt_binding
from OCC.Display.backend import load_backend, get_qt_modules
load_backend(select_qt_binding().lower())
QtCore, _, QtWidgets, _ = get_qt_modules()

from curvature_segmentation import CurvatureConfig
from i18n import set_language
from ui_panels import get_curvature_segment_params, get_user_segment_params


class CurvatureDialogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        cls.parent = QtWidgets.QWidget()

    def dialog(self, function, inspect):
        errors = []

        def callback():
            dialog = self.app.activeModalWidget()
            try:
                inspect(dialog)
                dialog.findChild(QtWidgets.QDialogButtonBox).button(QtWidgets.QDialogButtonBox.Ok).click()
            except BaseException as error:
                errors.append(error)
                dialog.reject()
        QtCore.QTimer.singleShot(10, callback)
        value = function()
        if errors:
            raise errors[0]
        return value

    def test_default_count_mode_and_switch_preserves_manual_values(self):
        config = CurvatureConfig(50, .2)

        def inspect(dialog):
            mode = dialog.findChild(QtWidgets.QComboBox, 'CurvatureMode')
            size = dialog.findChild(QtWidgets.QDoubleSpinBox, 'Curvature_max_size')
            details = dialog.findChild(QtWidgets.QWidget, 'CurvatureDetails')
            self.assertEqual(mode.currentData(), 'target_count')
            self.assertFalse(details.isVisible())
            self.assertTrue(size.isReadOnly())
            self.assertEqual(dialog.findChild(QtWidgets.QSpinBox, 'CurvatureTargetCount').value(), 100)
            exact = dialog.findChild(QtWidgets.QCheckBox, 'CurvatureExactCount')
            self.assertFalse(exact.isChecked())
            exact.setChecked(True)
            mode.setCurrentIndex(1)
            self.assertFalse(size.isReadOnly())
            size.setValue(73)
            mode.setCurrentIndex(0)
            self.assertTrue(size.isReadOnly())
            mode.setCurrentIndex(1)
            self.assertEqual(size.value(), 73)
            mode.setCurrentIndex(0)

        result = self.dialog(lambda: get_curvature_segment_params(config, parent=self.parent), inspect)
        self.assertEqual(result.mode, 'target_count')
        self.assertTrue(result.exact_count)
        self.assertEqual(result.config.max_size, 73)

    def test_legacy_values_restore_threshold_mode(self):
        config = CurvatureConfig(50, .2)
        saved = {'target': -1, 'values': dict(asdict(config), max_size=71)}

        def inspect(dialog):
            self.assertEqual(dialog.findChild(QtWidgets.QComboBox, 'CurvatureMode').currentData(), 'thresholds')
            self.assertEqual(dialog.findChild(QtWidgets.QDoubleSpinBox, 'Curvature_max_size').value(), 71)
            self.assertFalse(dialog.findChild(QtWidgets.QSpinBox, 'CurvatureTargetCount').isVisible())
        result = self.dialog(lambda: get_curvature_segment_params(config, saved, self.parent), inspect)
        self.assertEqual(result.mode, 'thresholds')
        self.assertEqual(result.config.max_size, 71)

    def test_count_settings_and_effective_parameters_restore(self):
        config = CurvatureConfig(50, .2)
        saved = {'mode': 'target_count', 'target_region_count': 25, 'exact_count': True,
                 'values': asdict(config), 'auto_values': dict(asdict(config), max_size=180)}

        def inspect(dialog):
            self.assertEqual(dialog.findChild(QtWidgets.QSpinBox, 'CurvatureTargetCount').value(), 25)
            self.assertTrue(dialog.findChild(QtWidgets.QCheckBox, 'CurvatureExactCount').isChecked())
            self.assertEqual(dialog.findChild(QtWidgets.QDoubleSpinBox, 'Curvature_max_size').value(), 180)
        result = self.dialog(lambda: get_curvature_segment_params(config, saved, self.parent), inspect)
        self.assertEqual(result.target_region_count, 25)
        self.assertEqual(result.config.max_size, 50)

    def test_old_dialog_has_only_two_parameters_in_both_languages(self):
        for language in ('en', 'zh_CN'):
            set_language(language)

            def inspect(dialog):
                self.assertEqual(len(dialog.findChildren(QtWidgets.QSpinBox)), 2)
                self.assertEqual(dialog.layout().rowCount(), 3)
            self.assertEqual(self.dialog(lambda: get_user_segment_params(self.parent), inspect), (3, 3))
            self.assertEqual(self.dialog(lambda: get_user_segment_params(self.parent, {'u': 9, 'v': 11}), inspect), (9, 11))


if __name__ == '__main__':
    unittest.main()
