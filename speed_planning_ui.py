"""Qt dialogs used by the integrated speed-planning workflow."""

from i18n import tr


def _qt():
    from OCC.Display.backend import get_qt_modules
    QtCore, QtGui, QtWidgets, QtOpenGL = get_qt_modules()
    return QtCore, QtWidgets


def _exec(dialog):
    method = getattr(dialog, "exec", None) or getattr(dialog, "exec_")
    return method()


def _double_spin(QtWidgets, minimum, maximum, value, decimals=2, suffix=""):
    box = QtWidgets.QDoubleSpinBox()
    box.setRange(minimum, maximum)
    box.setValue(value)
    box.setDecimals(decimals)
    if suffix:
        box.setSuffix(" " + suffix)
    return box


def _translate_dialog_buttons(QtWidgets, buttons):
    for standard_button, key in (
            (QtWidgets.QDialogButtonBox.Ok, "common.ok"),
            (QtWidgets.QDialogButtonBox.Cancel, "common.cancel")):
        button = buttons.button(standard_button)
        if button is not None:
            button.setText(tr(key))


def get_speed_planning_settings(parent=None, current=None):
    QtCore, QtWidgets = _qt()
    dialog = QtWidgets.QDialog(parent)
    dialog.setWindowTitle(tr("dialog.speed.title"))
    dialog.setMinimumWidth(500)
    layout = QtWidgets.QVBoxLayout(dialog)

    explanation = QtWidgets.QLabel(tr("dialog.speed.explanation"))
    explanation.setWordWrap(True)
    layout.addWidget(explanation)

    form = QtWidgets.QFormLayout()
    algorithm = QtWidgets.QComboBox()
    algorithm.addItem(tr("dialog.speed.algorithm_deterministic"), "deterministic")
    algorithm.addItem(tr("dialog.speed.algorithm_double_q"), "double_q")
    form.addRow(tr("dialog.speed.algorithm"), algorithm)

    widgets = {
        "min_linear_speed": _double_spin(QtWidgets, 0.1, 5000, 20, suffix="mm/s"),
        "max_linear_speed": _double_spin(QtWidgets, 0.1, 5000, 250, suffix="mm/s"),
        "max_linear_accel": _double_spin(QtWidgets, 0.1, 50000, 500, suffix="mm/s^2"),
        "max_lateral_accel": _double_spin(QtWidgets, 0.1, 50000, 300, suffix="mm/s^2"),
        "max_angular_speed": _double_spin(QtWidgets, 0.1, 1000, 60, suffix="deg/s"),
        "max_angular_accel": _double_spin(QtWidgets, 0.1, 10000, 180, suffix="deg/s^2"),
        "command_joint_speed": _double_spin(QtWidgets, 0.1, 1000, 60, suffix="deg/s"),
        "command_joint_accel": _double_spin(QtWidgets, 0.1, 10000, 180, suffix="deg/s^2"),
        "start_speed": _double_spin(QtWidgets, 0.1, 5000, 20, suffix="mm/s"),
        "end_speed": _double_spin(QtWidgets, 0.1, 5000, 20, suffix="mm/s"),
        "safety_factor": _double_spin(QtWidgets, 0.1, 1.0, 0.90, decimals=3),
        "accel_margin_factor": _double_spin(QtWidgets, 1.0, 2.0, 1.10, decimals=3),
    }
    current = current or {}
    algorithm_index = algorithm.findData(current.get("algorithm", "deterministic"))
    if algorithm_index >= 0:
        algorithm.setCurrentIndex(algorithm_index)
    for key, widget in widgets.items():
        if key in current:
            widget.setValue(float(current[key]))
    for key, widget in widgets.items():
        form.addRow(tr("dialog.speed." + key), widget)

    speed_levels = QtWidgets.QSpinBox()
    speed_levels.setRange(3, 100)
    speed_levels.setValue(15)
    episodes = QtWidgets.QSpinBox()
    episodes.setRange(10, 1000000)
    episodes.setValue(5000)
    seed = QtWidgets.QSpinBox()
    seed.setRange(0, 2147483647)
    seed.setValue(7)
    if "speed_levels" in current:
        speed_levels.setValue(int(current["speed_levels"]))
    if "training_episodes" in current:
        episodes.setValue(int(current["training_episodes"]))
    if "random_seed" in current:
        seed.setValue(int(current["random_seed"]))
    form.addRow(tr("dialog.speed.speed_levels"), speed_levels)
    form.addRow(tr("dialog.speed.episodes"), episodes)
    form.addRow(tr("dialog.speed.seed"), seed)
    layout.addLayout(form)

    warning = QtWidgets.QLabel(tr("dialog.speed.warning"))
    warning.setWordWrap(True)
    layout.addWidget(warning)

    buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
    _translate_dialog_buttons(QtWidgets, buttons)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addWidget(buttons)
    if _exec(dialog) != QtWidgets.QDialog.Accepted:
        return None
    result = {key: widget.value() for key, widget in widgets.items()}
    result.update({
        "algorithm": algorithm.currentData(),
        "speed_levels": speed_levels.value(),
        "training_episodes": episodes.value(),
        "random_seed": seed.value(),
    })
    return result


def _robodk_robot_field(QtWidgets, name):
    field = QtWidgets.QComboBox()
    field.setEditable(True)
    field.addItems(["UR10", "AUBO-i16"])
    field.setCurrentText(name)
    return field


def get_robodk_import_settings(parent=None, import_kind="speed", mapping_metadata=None):
    if import_kind not in ("speed", "path"):
        raise ValueError("import_kind must be 'speed' or 'path'")
    QtCore, QtWidgets = _qt()
    dialog = QtWidgets.QDialog(parent)
    dialog.setWindowTitle(tr("dialog.robodk.{}_title".format(import_kind)))
    dialog.setMinimumWidth(440)
    layout = QtWidgets.QFormLayout(dialog)
    preferences = QtCore.QSettings(QtCore.QSettings.IniFormat,
                                   QtCore.QSettings.UserScope,
                                   "ScanningPathPlanner", "UI")
    mapping_metadata = mapping_metadata or {}

    def item_name(key, default):
        return (mapping_metadata.get("expected_robodk_" + key) or
                str(preferences.value("robodk/" + key, default)))

    robot = _robodk_robot_field(QtWidgets, item_name("robot_name", "UR10"))
    frame = QtWidgets.QLineEdit(item_name("frame_name", "Frame 2"))
    tool = QtWidgets.QLineEdit(item_name("tool_name", "Creaform MetraSCAN"))
    program = QtWidgets.QLineEdit(
        "IntegratedSpeedPlan" if import_kind == "speed" else "IntegratedPlannedPath")
    prefix = QtWidgets.QLineEdit()
    prefix.setPlaceholderText(tr("dialog.robodk.prefix_placeholder"))
    first_move = QtWidgets.QComboBox()
    first_move.addItem(tr("dialog.robodk.movej_then_movel"), "movej")
    first_move.addItem(tr("dialog.robodk.all_movel"), "movel")
    replace = QtWidgets.QCheckBox(tr("dialog.robodk.replace_items"))
    layout.addRow(tr("dialog.robodk.robot"), robot)
    layout.addRow(tr("dialog.robodk.frame"), frame)
    layout.addRow(tr("dialog.robodk.tool"), tool)
    layout.addRow(tr("dialog.robodk.program"), program)
    layout.addRow(tr("dialog.robodk.prefix"), prefix)
    layout.addRow(tr("dialog.robodk.first_move"), first_move)
    layout.addRow(tr("dialog.robodk.replace"), replace)
    buttons = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
    _translate_dialog_buttons(QtWidgets, buttons)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    if _exec(dialog) != QtWidgets.QDialog.Accepted:
        return None
    return {
        "robot_name": robot.currentText().strip(),
        "frame_name": frame.text().strip(),
        "tool_name": tool.text().strip(),
        "program_name": program.text().strip(),
        "target_prefix": prefix.text().strip(),
        "first_move": first_move.currentData(),
        "replace": replace.isChecked(),
    }


def get_robodk_mapping_settings(parent=None):
    """Collect exact RoboDK item names for a read-only station capture."""
    _QtCore, QtWidgets = _qt()
    preferences = _QtCore.QSettings(_QtCore.QSettings.IniFormat,
                                    _QtCore.QSettings.UserScope,
                                    "ScanningPathPlanner", "UI")
    dialog = QtWidgets.QDialog(parent)
    dialog.setWindowTitle(tr("dialog.robodk.mapping_title"))
    dialog.setMinimumWidth(460)
    layout = QtWidgets.QFormLayout(dialog)
    robot = _robodk_robot_field(QtWidgets, str(preferences.value("robodk/robot_name", "UR10")))
    frame = QtWidgets.QLineEdit(str(preferences.value("robodk/frame_name", "Frame 2")))
    tool = QtWidgets.QLineEdit(str(preferences.value("robodk/tool_name", "Creaform MetraSCAN")))
    explanation = QtWidgets.QLabel(tr("dialog.robodk.mapping_explanation"))
    explanation.setWordWrap(True)
    layout.addRow(explanation)
    layout.addRow(tr("dialog.robodk.robot"), robot)
    layout.addRow(tr("dialog.robodk.frame"), frame)
    layout.addRow(tr("dialog.robodk.tool"), tool)
    buttons = QtWidgets.QDialogButtonBox(
        QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
    _translate_dialog_buttons(QtWidgets, buttons)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    if _exec(dialog) != QtWidgets.QDialog.Accepted:
        return None
    return {
        "robot_name": robot.currentText().strip(),
        "frame_name": frame.text().strip(),
        "tool_name": tool.text().strip(),
    }
