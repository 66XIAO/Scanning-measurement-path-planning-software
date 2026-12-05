import re


def pythonocc_version_tuple(version):
    """Extract a comparable three-part version from pythonOCC version text."""
    numbers = [int(value) for value in re.findall(r"\d+", str(version))[:3]]
    return tuple((numbers + [0, 0, 0])[:3])


def supports_background_occ_objects(version):
    """Return whether this runtime is known-safe for OCC object worker transfer.

    The integrated worker workflow was validated with pythonOCC/OCCT 7.9.3.
    Older local 7.4 builds crash in TKV3d/TKXSBase when B-Rep objects created
    by a QThread are later consumed by the GUI thread, so they must use the
    synchronous compatibility path.
    """
    return pythonocc_version_tuple(version) >= (7, 9, 0)


def create_background_worker_class(QtCore):
    Signal = getattr(QtCore, "pyqtSignal", getattr(QtCore, "Signal", None))
    if Signal is None:
        raise RuntimeError("The selected Qt binding does not expose Signal/pyqtSignal")

    class BackgroundWorker(QtCore.QThread):
        finished_with_result = Signal(object)
        failed_with_error = Signal(str)

        def __init__(self, fn, parent=None):
            super().__init__(parent)
            self.fn = fn

        def run(self):
            try:
                self.finished_with_result.emit(self.fn())
            except Exception as e:
                import traceback
                self.failed_with_error.emit("{}\n{}".format(str(e), traceback.format_exc()))

    return BackgroundWorker


class TaskRunner:
    def __init__(self, QtCore, QtWidgets, get_parent):
        self.QtCore = QtCore
        self.QtWidgets = QtWidgets
        self.get_parent = get_parent
        self.BackgroundWorker = create_background_worker_class(QtCore)
        self.active_workers = []
        self.active_progress_dialogs = []

    def run(self, title, message, work_fn, success_fn, error_fn=None, cancel_event=None):
        parent = self.get_parent()
        progress = self.QtWidgets.QProgressDialog(message, None, 0, 0, parent)
        if cancel_event is not None:
            from i18n import tr
            progress.setCancelButtonText(tr("common.cancel"))
            progress.canceled.connect(cancel_event.set)
        progress.setWindowTitle(title)
        progress.setWindowModality(self.QtCore.Qt.WindowModal)
        progress.setMinimumDuration(0)
        progress.setAutoClose(False)
        progress.setAutoReset(False)
        progress.show()

        worker = self.BackgroundWorker(work_fn, parent)
        self.active_workers.append(worker)
        self.active_progress_dialogs.append(progress)

        def cleanup():
            if cancel_event is not None:
                # Closing a QProgressDialog can emit canceled on some bindings;
                # successful cleanup must not turn the result into a cancel.
                progress.canceled.disconnect(cancel_event.set)
            progress.close()
            if worker in self.active_workers:
                self.active_workers.remove(worker)
            if progress in self.active_progress_dialogs:
                self.active_progress_dialogs.remove(progress)
            progress.deleteLater()
            worker.deleteLater()

        def success(result):
            cleanup()
            success_fn(result)

        def failure(error_text):
            cleanup()
            if error_fn:
                error_fn(error_text)

        worker.finished_with_result.connect(success)
        worker.failed_with_error.connect(failure)
        worker.start()
        return worker
