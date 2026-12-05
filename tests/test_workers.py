import importlib
from threading import Event
import unittest

from runtime_environment import select_qt_binding
from workers import TaskRunner, pythonocc_version_tuple, supports_background_occ_objects


class OCCWorkerCompatibilityTests(unittest.TestCase):
    def test_version_parser_accepts_release_and_dev_versions(self):
        self.assertEqual(pythonocc_version_tuple("7.4.1-dev"), (7, 4, 1))
        self.assertEqual(pythonocc_version_tuple("7.9.3"), (7, 9, 3))

    def test_only_known_safe_runtime_uses_occ_worker_transfer(self):
        self.assertFalse(supports_background_occ_objects("7.4.1-dev"))
        self.assertFalse(supports_background_occ_objects("unknown"))
        self.assertTrue(supports_background_occ_objects("7.9.3"))
        self.assertTrue(supports_background_occ_objects("8.0.0"))


class TaskRunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        binding = select_qt_binding()
        cls.core = importlib.import_module(binding + ".QtCore")
        cls.widgets = importlib.import_module(binding + ".QtWidgets")
        cls.app = cls.widgets.QApplication.instance() or cls.widgets.QApplication([])

    def test_completed_task_releases_its_progress_dialog(self):
        parent = self.widgets.QWidget()
        runner = TaskRunner(self.core, self.widgets, lambda: parent)
        loop = self.core.QEventLoop()
        timeout = self.core.QTimer()
        timeout.setSingleShot(True)
        timeout.timeout.connect(loop.quit)
        results = []
        cancelled = Event()

        def completed(result):
            results.append(result)
            loop.quit()

        runner.run("Task", "Working", lambda: 42, completed, cancel_event=cancelled)
        timeout.start(5000)
        run_loop = getattr(loop, "exec", None) or loop.exec_
        run_loop()
        self.core.QCoreApplication.sendPostedEvents(None, self.core.QEvent.DeferredDelete)

        self.assertEqual(results, [42])
        self.assertFalse(cancelled.is_set())
        self.assertEqual(parent.findChildren(self.widgets.QProgressDialog), [])


if __name__ == "__main__":
    unittest.main()
