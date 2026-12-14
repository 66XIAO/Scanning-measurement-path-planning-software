"""Qt palette, icons and integrated command ribbon."""
from pathlib import Path
from string import Template
import importlib
import sys
from i18n import tr

ASSET_ROOT = Path(__file__).resolve().parent / "assets"
ICON_ROOT = ASSET_ROOT / "icons"
ACTION_ICONS = {
    "action.new_workstation": "workstation-new", "action.open_workstation": "workstation-open",
    "action.save_workstation": "workstation-save", "action.save_workstation_as": "workstation-save",
    "action.create_operation_panel": "workflow",
    "action.import_model": "import-model", "action.clear_model": "clear",
    "action.exit_program": "exit", "action.select_single_face": "select-face",
    "action.segment_faces": "segment", "action.get_centers": "centers",
    "action.segment_curvature": "segment",
    "action.generate_center_viewpoints": "viewpoints",
    "action.generate_candidate_viewpoints": "viewpoints",
    "action.filter_optimal_viewpoints": "optimize", "action.plan_path": "path",
    "action.reverse_path": "path",
    "action.toggle_collision_detection": "collision",
    "action.set_sensor_parameters": "sensor", "action.create_sensor_volumes": "sensor",
    "action.generate_min_bounding_boxes": "bounding-box",
    "action.execute_collision_detection": "collision",
    "action.demo_collision_detection": "collision", "action.toggle_model_layer": "layers",
    "action.toggle_workpiece_coordinate_system": "axes",
    "action.configure_local_frames": "axes",
    "action.toggle_face_centers": "centers", "action.toggle_normal_lines": "normals",
    "action.toggle_all_viewpoints": "viewpoints",
    "action.toggle_optimal_viewpoints": "optimize", "action.toggle_planned_path": "path",
    "action.toggle_sensor_volumes": "sensor", "action.toggle_obb_boxes": "bounding-box",
    "action.create_workflow_panel": "workflow", "action.create_layer_panel": "layers",
    "action.connect_sequentially": "path", "action.solve_greedy": "optimize",
    "action.solve_abc": "optimize", "action.solve_mscga": "optimize",
    "action.analyze_ur10_reachability": "robot",
    "action.repair_ur10_reachability": "repair",
    "action.import_planned_path_robodk": "robot", "action.plan_path_speeds": "speed",
    "action.export_speed_plan_csv": "export", "action.import_speed_plan_robodk": "robot",
    "action.capture_robodk_mapping": "calibration", "action.load_extrinsic": "calibration",
    "action.clear_extrinsic": "clear", "action.export_path_csv": "export",
    "language.english": "language", "language.chinese": "language",
    "language.load_json": "language", "action.show_usage": "help",
    "action.view_fit": "camera", "action.view_iso": "camera",
    "action.view_front": "camera", "action.view_back": "camera",
    "action.view_left": "camera", "action.view_right": "camera",
    "action.view_top": "camera", "action.view_bottom": "camera",
    "action.view_orthographic": "camera", "action.view_perspective": "camera",
    "action.view_shaded": "layers", "action.view_wireframe": "bounding-box",
    "action.view_edges": "bounding-box",
    "action.view_screenshot": "camera",
    "action.configure_favorites": "settings", "action.configure_shortcuts": "settings",
    "action.configure_colors": "settings",
    "action.configure_viewpoints": "viewpoints",
    "viewpoints.pose.title": "axes", "viewpoints.score.title": "filter",
    "action.configure_robodk": "robot", "action.export_ui_config": "export",
    "action.import_ui_config": "import-model", "action.reset_ui_config": "clear",
    "action.show_mouse_guide": "help", "action.show_shortcuts": "help",
    "action.show_diagnostics": "help", "action.show_about": "help",
    "action.search_help": "help",
    "action.default_layout": "workflow", "action.focus_layout": "workflow",
    "action.toggle_fullscreen": "camera", "action.save_named_layout": "workstation-save",
    "action.restore_named_layout": "workstation-open",
    "action.delete_named_layout": "clear",
}
RIBBON_PAGES = (
    ("ribbon.file", (
        ("ribbon.group.workstation", ("action.new_workstation", "action.open_workstation", "action.save_workstation", "action.save_workstation_as")),
        ("ribbon.group.file", ("action.import_model", "action.clear_model")),
        ("ribbon.group.application", ("action.exit_program",)))),
    ("ribbon.path_planning", (
        ("ribbon.group.surface", ("action.select_single_face", "action.segment_faces", "action.segment_curvature", "action.get_centers")),
        ("ribbon.group.viewpoints", ("action.generate_center_viewpoints", "action.generate_candidate_viewpoints", "action.filter_optimal_viewpoints")),
        ("ribbon.group.path", ("action.connect_sequentially", "action.solve_greedy",
                              "action.solve_abc", "action.solve_mscga", "action.plan_path",
                              "action.reverse_path")),
        ("ribbon.group.speed", ("action.plan_path_speeds",)))),
    ("ribbon.collision", (
        ("ribbon.group.sensor", ("action.toggle_collision_detection", "action.set_sensor_parameters", "action.create_sensor_volumes")),
        ("ribbon.group.bounds", ("action.generate_min_bounding_boxes", "action.execute_collision_detection", "action.demo_collision_detection")))),
    ("ribbon.calibration_export", (
        ("ribbon.group.calibration", ("action.capture_robodk_mapping", "action.load_extrinsic", "action.clear_extrinsic")),
        ("ribbon.group.robot", ("action.analyze_ur10_reachability", "action.repair_ur10_reachability", "action.import_planned_path_robodk", "action.import_speed_plan_robodk")),
        ("ribbon.group.export", ("action.export_path_csv", "action.export_speed_plan_csv")))),
    ("ribbon.view", (
        ("ribbon.group.camera", ("action.view_fit", "action.view_iso", "action.view_front", "action.view_back", "action.view_left", "action.view_right", "action.view_top", "action.view_bottom")),
        ("ribbon.group.display", ("action.view_orthographic", "action.view_perspective", "action.view_shaded", "action.view_wireframe", "action.view_edges", "action.view_screenshot", "action.configure_local_frames")),
        ("ribbon.group.panels", ("action.create_workflow_panel", "action.create_layer_panel", "action.create_operation_panel", "viewpoints.pose.title", "viewpoints.score.title")),
        ("ribbon.group.layout", ("action.default_layout", "action.focus_layout", "action.toggle_fullscreen", "action.save_named_layout", "action.restore_named_layout", "action.delete_named_layout")),
        ("ribbon.group.layers", ("action.toggle_model_layer", "action.toggle_workpiece_coordinate_system", "action.toggle_face_centers", "action.toggle_normal_lines", "action.toggle_all_viewpoints", "action.toggle_optimal_viewpoints", "action.toggle_planned_path", "action.toggle_sensor_volumes", "action.toggle_obb_boxes")))),
    ("ribbon.settings", (
        ("ribbon.group.language", ("language.chinese", "language.english", "language.load_json")),
        ("ribbon.group.preferences", ("action.configure_favorites", "action.configure_shortcuts", "action.configure_colors", "action.configure_robodk", "action.export_ui_config", "action.import_ui_config", "action.reset_ui_config")),
        ("ribbon.group.scan", ("action.configure_viewpoints",)))),
    ("ribbon.help", (
        ("ribbon.group.support", ("action.search_help", "action.show_usage", "action.show_mouse_guide", "action.show_shortcuts", "action.show_diagnostics", "action.show_about")),)),
)
SIZES = {"compact": (20, 9, 72), "standard": (28, 10, 84), "large": (36, 11, 96)}
DROPDOWN_GROUPS = {
    "ribbon.group.workstation": "ribbon.dropdown.workstation",
    "ribbon.group.layers": "ribbon.dropdown.layers",
    "ribbon.group.camera": "ribbon.dropdown.camera",
    "ribbon.group.layout": "ribbon.dropdown.layout",
    "ribbon.group.bounds": "ribbon.dropdown.collision",
}
_ribbon = None
THEME_COLORS = {
    "light": dict(window="#F3F5F7", base="#FFFFFF", alternate="#F2F6F9",
                  raised="#E8EDF1", text="#263238", divider="#D4DCE3", border="#AEBCC7",
                  button="#E7F2F9", pressed="#D3E9F6", selection="#9ACCE8", accent="#2878B8"),
    "dark": dict(window="#20272E", base="#29333C", alternate="#303D47",
                 raised="#34424C", text="#EBF3F8", divider="#526371", border="#7D93A3",
                 button="#35536A", pressed="#45667C", selection="#3774A0", accent="#8DC9ED"),
    "high_contrast": dict(window="#000000", base="#000000", alternate="#121212",
                          raised="#151515", text="#FFFFFF", divider="#FFFFFF", border="#FFFFFF",
                          button="#202020", pressed="#404040", selection="#FFFF00", accent="#FFFF00"),
}
SHORT_LABELS = {
    "action.save_workstation_as": "save_as",
    "action.select_single_face": "select_face",
    "action.generate_center_viewpoints": "center_viewpoints",
    "action.generate_candidate_viewpoints": "candidate_viewpoints",
    "action.filter_optimal_viewpoints": "filter_viewpoints",
    "action.connect_sequentially": "sequential",
    "action.solve_greedy": "greedy",
    "action.solve_abc": "abc",
    "action.solve_mscga": "mscga",
    "action.plan_path_speeds": "speed",
    "action.capture_robodk_mapping": "capture_mapping",
    "action.analyze_ur10_reachability": "reachability",
    "action.repair_ur10_reachability": "repair",
    "action.import_planned_path_robodk": "import_path",
    "action.import_speed_plan_robodk": "import_speed",
    "action.export_speed_plan_csv": "export_speed",
    "action.configure_favorites": "favorites",
    "action.configure_shortcuts": "shortcuts",
    "action.configure_colors": "colors",
    "action.configure_robodk": "robodk",
    "action.export_ui_config": "export_config",
    "action.import_ui_config": "import_config",
    "action.reset_ui_config": "reset_config",
    "action.view_screenshot": "screenshot",
}


def _button_label(action):
    key = SHORT_LABELS.get(str(action.property("i18n_key")))
    return tr("ribbon.short." + key) if key else action.text().replace("&", "")


def load_icon(QtGui, name):
    path = ASSET_ROOT / "app_icon.svg" if name == "app" else ICON_ROOT / (name + ".svg")
    if not path.is_file():
        raise RuntimeError("UI icon asset is missing: {}".format(path))
    return _load_svg_icon(QtGui, str(path))


def _load_svg_icon(QtGui, path):
    """Retain native vector icons, with a fallback for broken SVG icon plugins.

    QIcon can be non-null even when its SVG engine cannot produce any pixels.
    QtSvg's renderer can still work in that runtime. Keep multiple raster sizes
    for ribbon sizes and high-DPI screens without changing the SVG assets.
    The caller owns the icon: no global Qt cache may outlive QApplication.
    """
    icon = QtGui.QIcon(path)
    if not icon.pixmap(32, 32).isNull():
        return icon
    binding = QtGui.__name__.split(".", 1)[0]
    try:
        renderer_class = importlib.import_module(binding + ".QtSvg").QSvgRenderer
    except (ImportError, OSError) as exc:
        raise RuntimeError("SVG icon engine and renderer are unavailable: {}".format(path)) from exc
    renderer = renderer_class(path)
    if not renderer.isValid():
        raise RuntimeError("Invalid SVG icon asset: {}".format(path))
    icon = QtGui.QIcon()
    for size in (16, 20, 24, 28, 32, 36, 40, 48, 56, 64, 72, 80, 96, 128, 256):
        pixmap = QtGui.QPixmap(size, size)
        pixmap.fill(QtGui.QColor(0, 0, 0, 0))
        painter = QtGui.QPainter(pixmap)
        try:
            renderer.render(painter)
        finally:
            painter.end()
        icon.addPixmap(pixmap)
    return icon


def decorate_action(QtGui, action, translation_key):
    icon_name = ACTION_ICONS.get(translation_key)
    if icon_name:
        action.setIcon(load_icon(QtGui, icon_name))


def _luminance(color):
    channels = color.getRgbF()[:3]
    linear = [value / 12.92 if value <= .04045 else ((value + .055) / 1.055) ** 2.4
              for value in channels]
    return .2126 * linear[0] + .7152 * linear[1] + .0722 * linear[2]


def _contrast(first, second):
    low, high = sorted((_luminance(first), _luminance(second)))
    return (high + .05) / (low + .05)


def _visible_ink(QtGui, desired, *backgrounds, minimum=4.5):
    surfaces = [QtGui.QColor(value) for value in backgrounds]

    def contrast(color):
        return min(_contrast(QtGui.QColor(color), surface) for surface in surfaces)

    if contrast(desired) >= minimum:
        return desired
    return max(("#000000", "#FFFFFF"), key=contrast)


def _theme_colors(QtGui, settings):
    scheme = str(settings.value("colorScheme", "light"))
    colors = dict(THEME_COLORS.get(scheme, THEME_COLORS["light"]))
    colors["panel"] = colors["base"]
    for key, role in (("surfaceColor", "window"), ("textColor", "text"), ("accentColor", "accent")):
        color = QtGui.QColor(str(settings.value(key, "")))
        if color.isValid():
            colors[role] = color.name()
            if role == "window":
                colors["panel"] = colors["window"]

    # Keep the requested color wherever it is readable. The window, input
    # surfaces and selection can have different brightness, especially with
    # overrides, so resolve their foregrounds independently.
    for role, surfaces in (
            ("window_text", ("window", "panel")), ("base_text", ("base", "alternate")),
            ("raised_text", ("raised",)), ("button_text", ("button", "pressed")),
            ("selection_text", ("selection",))):
        colors[role] = _visible_ink(QtGui, colors["text"], *(colors[surface] for surface in surfaces))
    colors["link"] = _visible_ink(QtGui, colors["accent"], colors["base"])
    colors["accent_button_text"] = _visible_ink(QtGui, "#FFFFFF", colors["accent"])
    colors["focus"] = _visible_ink(QtGui, colors["accent"], colors["base"], minimum=3)
    colors["indicator_border"] = _visible_ink(
        QtGui, colors["border"], colors["window"], colors["panel"], minimum=3)
    # Fusion draws the dock title with the window foreground. A custom window
    # color may require its own title background to keep that text readable.
    colors["dock_title"] = colors["raised"]
    if _contrast(QtGui.QColor(colors["window_text"]), QtGui.QColor(colors["raised"])) < 4.5:
        colors["dock_title"] = colors["window"]

    for role in ("window", "base", "button"):
        surface = QtGui.QColor(colors[role])
        text_color = QtGui.QColor(colors[role + "_text"])
        muted = QtGui.QColor.fromRgbF(
            *(first * .75 + second * .25 for first, second in
              zip(text_color.getRgbF()[:3], surface.getRgbF()[:3]))).name()
        colors[role + "_disabled"] = muted
        if role == "base":
            colors["placeholder"] = _visible_ink(QtGui, muted, colors["base"])
    return colors


def _application_palette(QtGui, colors):
    # Fusion's native controls (including popup delegates and text viewports)
    # still draw from QPalette even when their parents have a stylesheet.
    palette = QtGui.QPalette()
    roles = {
        "Window": "window", "WindowText": "window_text", "Text": "base_text",
        "Base": "base", "AlternateBase": "alternate", "Button": "button",
        "ButtonText": "button_text", "Highlight": "selection", "HighlightedText": "selection_text",
        "ToolTipBase": "base", "ToolTipText": "base_text", "PlaceholderText": "placeholder",
        "Link": "link", "LinkVisited": "link", "Light": "raised", "Midlight": "divider",
        "Mid": "border", "Dark": "divider", "Shadow": "border", "BrightText": "selection_text",
    }
    for role, key in roles.items():
        palette.setColor(getattr(QtGui.QPalette, role), QtGui.QColor(colors[key]))
    for role, key in (("WindowText", "window_disabled"), ("Text", "base_disabled"),
                      ("ButtonText", "button_disabled")):
        palette.setColor(QtGui.QPalette.Disabled, getattr(QtGui.QPalette, role), QtGui.QColor(colors[key]))
    return palette


def _control_images(QtCore, QtGui, app, colors):
    """Draw small control symbols for QSS without relying on SVG plugins.

    Retain the temporary directory with QApplication so stylesheet URLs stay
    valid. Drawing at twice the logical size also keeps high-DPI arrows sharp.
    """
    directory = getattr(app, "_theme_icon_directory", None)
    if directory is None:
        directory = QtCore.QTemporaryDir()
        if not directory.isValid():
            raise RuntimeError("Cannot create theme icon directory")
        app._theme_icon_directory = directory
    shape = {
        "up": (20, 12, 2, (((2, 10), (10, 2), (18, 10)),)),
        "down": (20, 12, 2, (((2, 2), (10, 10), (18, 2)),)),
        "check": (24, 24, 3, (((4, 12), (9, 17), (20, 6)),)),
        "partial": (24, 24, 3, (((5, 12), (19, 12)),)),
        "close": (24, 24, 2.5, (((6, 6), (18, 18)), ((18, 6), (6, 18)))),
        "float": (24, 24, 2, (((4, 9), (4, 20), (15, 20), (15, 9), (4, 9)),
                              ((9, 9), (9, 4), (20, 4), (20, 15), (15, 15)))),
    }
    arrow = _visible_ink(QtGui, colors["raised_text"], colors["raised"], colors["button"], colors["pressed"])
    symbols = (
        ("up_normal", "up", arrow, 255), ("down_normal", "down", arrow, 255),
        ("up_disabled", "up", arrow, 85), ("down_disabled", "down", arrow, 85),
        ("check", "check", colors["selection_text"], 255),
        ("check_disabled", "check", colors["base_disabled"], 255),
        ("partial", "partial", colors["selection_text"], 255),
        ("partial_disabled", "partial", colors["base_disabled"], 255),
        ("dock_close", "close", colors["window_text"], 255),
        ("dock_float", "float", colors["window_text"], 255),
    )
    paths = {}
    for name, symbol, color, alpha in symbols:
        ink = QtGui.QColor(color)
        ink.setAlpha(alpha)
        path = Path(directory.path()) / (name + "_{:08x}.png".format(ink.rgba()))
        if not path.is_file():
            width, height, weight, strokes = shape[symbol]
            image = QtGui.QImage(width, height, QtGui.QImage.Format_ARGB32_Premultiplied)
            image.fill(QtCore.Qt.transparent)
            painter = QtGui.QPainter(image)
            try:
                painter.setRenderHint(QtGui.QPainter.Antialiasing)
                pen = QtGui.QPen(ink)
                pen.setWidthF(weight)
                pen.setCapStyle(QtCore.Qt.RoundCap)
                pen.setJoinStyle(QtCore.Qt.RoundJoin)
                painter.setPen(pen)
                for points in strokes:
                    painter.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(x, y) for x, y in points]))
            finally:
                painter.end()
            if not image.save(str(path)):
                raise RuntimeError("Cannot save theme icon: " + name)
        paths[name] = path.as_posix()
    return paths


APPLICATION_STYLE = Template("""
    QMainWindow, QDialog { background: $window; color: $window_text; }
    QTabWidget::pane, QToolBar { background: $panel; border: 0; border-bottom: 1px solid $divider; }
    QTabBar::tab { background: $window; color: $window_text; padding: 8px 16px; border: 1px solid $divider; }
    QTabBar::tab:selected { background: $base; color: $link; border-bottom: 2px solid $focus; }
    QTabBar::tab:disabled { color: $window_disabled; }
    QToolButton {
        color: $window_text; background: transparent;
        border: 1px solid transparent; border-radius: 5px; padding: 3px;
    }
    QToolButton:hover { background: $button; color: $button_text; border-color: $focus; }
    QToolButton:pressed, QToolButton:checked { background: $pressed; color: $button_text; }
    QToolButton:disabled { color: $window_disabled; }
    QToolButton#SceneTreeVisibleOnly {
        background: $base; border: 1px solid $border; border-radius: 4px; padding: 4px;
    }
    QToolButton#SceneTreeVisibleOnly:hover { border-color: $focus; }
    QToolButton#SceneTreeVisibleOnly:checked { background: $selection; border-color: $focus; }
    QToolButton[workflowCard="true"] {
        background: $panel; color: $window_text;
        border: 1px solid $divider; border-radius: 6px; padding: 6px;
    }
    QToolButton[workflowCard="true"]:hover { background: $button; color: $button_text; border-color: $focus; }
    QMenu { background: $base; color: $base_text; border: 1px solid $border; }
    QMenu::item { padding: 6px 24px; }
    QMenu::item:selected { background: $selection; color: $selection_text; }
    QMenu::item:disabled { color: $base_disabled; }
    QDockWidget { titlebar-close-icon: url("$dock_close"); titlebar-normal-icon: url("$dock_float"); }
    QDockWidget::title { background: $dock_title; padding: 7px; }
    QScrollArea, QScrollArea > QWidget > QWidget { background: $panel; border: 0; }
    QGroupBox {
        color: $window_text; border: 1px solid $divider; border-radius: 5px;
        margin-top: 8px; padding: 6px; font-weight: 600;
    }
    QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }
    QCheckBox:disabled, QRadioButton:disabled { color: $window_disabled; }
    QCheckBox { spacing: 6px; }
    QCheckBox::indicator {
        width: 13px; height: 13px; border-radius: 2px;
        border: 1px solid $indicator_border; background: $base;
    }
    QCheckBox::indicator:checked { background: $selection; image: url("$check"); }
    QCheckBox::indicator:indeterminate { background: $selection; image: url("$partial"); }
    QCheckBox::indicator:focus, QCheckBox::indicator:hover { border-color: $focus; }
    QCheckBox::indicator:disabled { background: $base; border-color: $border; }
    QCheckBox::indicator:checked:disabled { image: url("$check_disabled"); }
    QCheckBox::indicator:indeterminate:disabled { image: url("$partial_disabled"); }

    QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox, QAbstractItemView, QTextEdit, QPlainTextEdit {
        background: $base; color: $base_text; border: 1px solid $border;
        selection-background-color: $selection; selection-color: $selection_text;
    }
    QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox { border-radius: 4px; padding: 4px; }
    QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus, QTextEdit:focus, QPlainTextEdit:focus {
        border-color: $focus;
    }
    QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled { color: $base_disabled; }
    QAbstractItemView { alternate-background-color: $alternate; }
    QTreeWidget#SceneTree { show-decoration-selected: 1; border-color: $divider; }
    QTreeWidget#SceneTree::item { min-height: 21px; padding: 1px 0; }
    QHeaderView#SceneTreeColumns::section { padding: 4px 5px; }
    QTableView { gridline-color: $divider; }
    QHeaderView { background: $raised; }
    QHeaderView::section, QTableCornerButton::section {
        background: $raised; color: $raised_text; padding: 3px 5px;
        border: 0; border-right: 1px solid $divider; border-bottom: 1px solid $divider;
    }
    QComboBox { combobox-popup: 0; padding-right: 26px; }
    QComboBox QAbstractItemView { outline: 0; }
    QComboBox::drop-down {
        subcontrol-origin: border; subcontrol-position: top right; width: 23px;
        margin: 1px 1px 1px 0; border: 0; border-left: 1px solid $divider;
        border-top-right-radius: 3px; border-bottom-right-radius: 3px; background: $raised;
    }
    QComboBox::drop-down:hover, QComboBox::drop-down:on { background: $button; }

    QSpinBox, QDoubleSpinBox { padding-right: 26px; }
    QSpinBox::up-button, QDoubleSpinBox::up-button {
        subcontrol-origin: border; subcontrol-position: top right; width: 23px; margin: 1px 1px 0 0;
        border: 0; border-left: 1px solid $divider; border-bottom: 1px solid $divider;
        border-top-right-radius: 3px; background: $raised;
    }
    QSpinBox::down-button, QDoubleSpinBox::down-button {
        subcontrol-origin: border; subcontrol-position: bottom right; width: 23px; margin: 0 1px 1px 0;
        border: 0; border-left: 1px solid $divider; border-bottom-right-radius: 3px; background: $raised;
    }
    QSpinBox::up-button:hover, QSpinBox::down-button:hover,
    QDoubleSpinBox::up-button:hover, QDoubleSpinBox::down-button:hover { background: $button; }
    QSpinBox::up-button:pressed, QSpinBox::down-button:pressed,
    QDoubleSpinBox::up-button:pressed, QDoubleSpinBox::down-button:pressed { background: $pressed; }
    QSpinBox::up-arrow, QDoubleSpinBox::up-arrow { image: url("$up_normal"); width: 10px; height: 6px; }
    QComboBox::down-arrow, QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {
        image: url("$down_normal"); width: 10px; height: 6px;
    }
    QSpinBox::up-arrow:disabled, QSpinBox::up-arrow:off,
    QDoubleSpinBox::up-arrow:disabled, QDoubleSpinBox::up-arrow:off { image: url("$up_disabled"); }
    QComboBox::down-arrow:disabled, QSpinBox::down-arrow:disabled, QSpinBox::down-arrow:off,
    QDoubleSpinBox::down-arrow:disabled, QDoubleSpinBox::down-arrow:off { image: url("$down_disabled"); }
    QDoubleSpinBox[pathPointSpin="true"] { padding: 3px 0 3px 2px; }
    QDoubleSpinBox[pathPointSpin="true"]::up-button,
    QDoubleSpinBox[pathPointSpin="true"]::down-button { width: 15px; }
    QDoubleSpinBox[pathPointSpin="true"] QLineEdit {
        padding: 0; border: 0; background: transparent;
    }

    QPushButton { background: $button; color: $button_text; border: 1px solid $border; border-radius: 4px; padding: 5px 12px; }
    QPushButton:hover, QPushButton:pressed { background: $pressed; }
    QPushButton:default, QPushButton:focus { border-color: $focus; }
    QPushButton:disabled { color: $button_disabled; }
    QLabel#PathPointReference {
        background: $dock_title; color: $window_text; border-radius: 4px; padding: 6px 8px;
    }
    QFrame#PathPointFooterDivider { background: $divider; border: 0; max-height: 1px; }
    QPushButton#ApplyPathPoint:enabled {
        background: $accent; color: $accent_button_text; border-color: $accent;
    }
    QPushButton#ApplyPathPoint:focus, QPushButton#ApplyPathPoint:hover { border-color: $window_text; }
    QStatusBar { background: $raised; color: $raised_text; border-top: 1px solid $divider; }
    QToolTip { background: $base; color: $base_text; border: 1px solid $border; }
""")


def apply_application_theme(QtCore, QtGui, QtWidgets, window):
    app = QtWidgets.QApplication.instance()
    if app is None:
        return
    app.setApplicationName("Scanning Measurement Path Planner")
    icon = load_icon(QtGui, "app")
    app.setWindowIcon(icon)
    app.setStyle("Fusion")
    app.setFont(QtGui.QFont("Microsoft YaHei UI" if sys.platform == "win32" else "Sans Serif", 10))
    settings = QtCore.QSettings(QtCore.QSettings.IniFormat, QtCore.QSettings.UserScope,
                                "ScanningPathPlanner", "UI")
    colors = _theme_colors(QtGui, settings)
    images = _control_images(QtCore, QtGui, app, colors)
    app.setPalette(_application_palette(QtGui, colors))
    app.setStyleSheet(APPLICATION_STYLE.substitute(colors, **images))
    if window is not None:
        window.setWindowIcon(icon)


def create_primary_toolbar(QtCore, QtWidgets, window, actions):
    """Reuse menu QAction objects in one tabbed command area."""
    global _ribbon
    if window is None:
        return None
    old = window.findChild(QtWidgets.QToolBar, "PrimaryWorkflowToolbar")
    if old is not None:
        return old
    toolbar = QtWidgets.QToolBar(window)
    toolbar.setObjectName("PrimaryWorkflowToolbar")
    toolbar.setMovable(False)
    tabs = QtWidgets.QTabWidget(toolbar)
    tabs.setObjectName("CommandRibbon")
    tabs.setDocumentMode(True)
    tabs.setUsesScrollButtons(True)
    tabs.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
    settings = QtCore.QSettings(
        QtCore.QSettings.IniFormat, QtCore.QSettings.UserScope,
        "ScanningPathPlanner", "UI")
    size = str(settings.value("ribbonSize", "standard"))
    if size not in SIZES:
        size = "standard"
    buttons, group_titles, dropdowns = [], [], []
    for page_key, groups in RIBBON_PAGES:
        scroll = QtWidgets.QScrollArea(tabs)
        scroll.setWidgetResizable(True)
        scroll.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        page = QtWidgets.QWidget()
        row = QtWidgets.QHBoxLayout(page)
        row.setContentsMargins(6, 3, 6, 3)
        row.setSpacing(6)
        for group_key, keys in groups:
            box = QtWidgets.QGroupBox(tr(group_key))
            group_titles.append((box, group_key))
            box_row = QtWidgets.QHBoxLayout(box)
            box_row.setContentsMargins(4, 5, 4, 3)
            if group_key in DROPDOWN_GROUPS:
                menu_button = QtWidgets.QToolButton(box)
                menu_button.setObjectName("RibbonDropdown_" + group_key)
                menu_button.setText(tr(DROPDOWN_GROUPS[group_key]))
                menu_button.setToolButtonStyle(QtCore.Qt.ToolButtonTextUnderIcon)
                menu_button.setPopupMode(QtWidgets.QToolButton.InstantPopup)
                menu = QtWidgets.QMenu(menu_button)
                for key in keys:
                    action = actions.get(key)
                    if action is not None:
                        menu.addAction(action)
                if menu.actions():
                    menu_button.setIcon(menu.actions()[0].icon())
                menu_button.setMenu(menu)
                buttons.append(menu_button)
                dropdowns.append((menu_button, group_key))
                box_row.addWidget(menu_button)
                row.addWidget(box)
                continue
            for key in keys:
                action = actions.get(key)
                if action is None:
                    continue
                button = QtWidgets.QToolButton(box)
                button.setDefaultAction(action)
                button.setText(_button_label(action))
                button.setToolButtonStyle(QtCore.Qt.ToolButtonTextUnderIcon)
                button.setToolTip(action.text())
                buttons.append(button)
                box_row.addWidget(button)
            row.addWidget(box)
        row.addStretch(1)
        scroll.setWidget(page)
        tabs.addTab(scroll, tr(page_key))
    settings_page = tabs.widget(5).widget()
    settings_row = settings_page.layout()
    size_box = QtWidgets.QGroupBox(tr("ribbon.group.size"))
    group_titles.append((size_box, "ribbon.group.size"))
    size_row = QtWidgets.QHBoxLayout(size_box)
    for mode in SIZES:
        choice = QtWidgets.QToolButton(size_box)
        choice.setObjectName("RibbonSize_" + mode)
        choice.setText(tr("ribbon.size." + mode))
        choice.setToolButtonStyle(QtCore.Qt.ToolButtonTextOnly)
        choice.clicked.connect(lambda checked=False, selected=mode: set_ribbon_size(selected))
        size_row.addWidget(choice)
    settings_row.insertWidget(settings_row.count() - 1, size_box)
    collapse = QtWidgets.QToolButton(tabs)
    collapse.setObjectName("RibbonCollapse")
    collapse.setText("⌃")
    collapse.setToolTip(tr("ribbon.collapse"))
    def toggle_collapsed():
        collapsed = tabs.property("collapsed") == True
        tabs.setProperty("collapsed", not collapsed)
        if collapsed:
            tabs.setFixedHeight(_ribbon["expandedHeight"])
        else:
            tabs.setFixedHeight(tabs.tabBar().sizeHint().height() + 5)
        collapse.setText("⌃" if collapsed else "⌄")
        collapse.setToolTip(tr("ribbon.collapse" if collapsed else "ribbon.expand"))
    collapse.clicked.connect(toggle_collapsed)
    tabs.setCornerWidget(collapse, QtCore.Qt.TopRightCorner)
    toolbar.addWidget(tabs)
    toolbar.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Fixed)
    window.addToolBar(QtCore.Qt.TopToolBarArea, toolbar)
    window.menuBar().hide()
    _ribbon = {"toolbar": toolbar, "tabs": tabs, "groups": group_titles, "buttons": buttons,
               "dropdowns": dropdowns,
               "settings": settings, "QtCore": QtCore, "collapse": collapse}
    set_ribbon_size(size)
    return toolbar


def set_ribbon_size(size):
    if _ribbon is None or size not in SIZES:
        return
    icon_size, font_size, minimum_width = SIZES[size]
    for button in _ribbon["buttons"]:
        button.setIconSize(_ribbon["QtCore"].QSize(icon_size, icon_size))
        font = button.font()
        font.setPointSize(font_size)
        button.setFont(font)
        metrics = button.fontMetrics()
        label_width = metrics.horizontalAdvance(button.text()) + 16
        button.setFixedWidth(max(minimum_width, label_width))
        # Account for the active Qt style's icon/text/checkable-button padding.
        # Reset the previous minimum so switching from large to compact shrinks.
        button.setMinimumHeight(0)
        button.setMinimumHeight(max(icon_size + metrics.height() + 12,
                                    button.minimumSizeHint().height()))
    tabs = _ribbon["tabs"]
    body_height = 0
    scroll_height = 0
    for index in range(tabs.count()):
        scroll = tabs.widget(index)
        page = scroll.widget()
        page.layout().invalidate()
        page.layout().activate()
        body_height = max(body_height, page.minimumSizeHint().height())
        # Reserve horizontal scroll space so narrow windows do not clip buttons.
        scroll_height = max(scroll_height, scroll.frameWidth() * 2
                            + scroll.horizontalScrollBar().sizeHint().height())
    expanded_height = tabs.tabBar().sizeHint().height() + body_height + scroll_height + 2
    _ribbon["expandedHeight"] = expanded_height
    if not (_ribbon["tabs"].property("collapsed") == True):
        _ribbon["tabs"].setFixedHeight(expanded_height)
    _ribbon["settings"].setValue("ribbonSize", size)
    _ribbon["settings"].sync()


def ribbon_page(index):
    if _ribbon is not None:
        if isinstance(index, str):
            index = next((i for i, page in enumerate(RIBBON_PAGES)
                          if page[0] == index), 0)
        _ribbon["tabs"].setCurrentIndex(index)


def ensure_primary_ribbon_visible(window, expand=False):
    """Keep the sole command surface reachable after any saved Qt layout."""
    if _ribbon is None or window is None:
        return
    QtCore = _ribbon["QtCore"]
    toolbar = _ribbon["toolbar"]
    window.addToolBar(QtCore.Qt.TopToolBarArea, toolbar)
    toolbar.show()
    if expand and _ribbon["tabs"].property("collapsed") == True:
        _ribbon["collapse"].click()
    _ribbon["tabs"].show()


def retranslate_ribbon():
    if _ribbon is None:
        return
    for index, (key, _) in enumerate(RIBBON_PAGES):
        _ribbon["tabs"].setTabText(index, tr(key))
    for box, key in _ribbon["groups"]:
        box.setTitle(tr(key))
    for button in _ribbon["buttons"]:
        if button.defaultAction() is not None:
            button.setText(_button_label(button.defaultAction()))
            button.setToolTip(button.defaultAction().text())
    for button, key in _ribbon["dropdowns"]:
        button.setText(tr(DROPDOWN_GROUPS[key]))
        button.setToolTip(tr(key))
    tabs = _ribbon["tabs"]
    for mode in SIZES:
        size_button = tabs.findChild(type(_ribbon["collapse"]), "RibbonSize_" + mode)
        size_button.setText(tr("ribbon.size." + mode))
    collapsed = tabs.property("collapsed") == True
    _ribbon["collapse"].setToolTip(tr("ribbon.expand" if collapsed else "ribbon.collapse"))
    current_size = str(_ribbon["settings"].value("ribbonSize", "standard"))
    set_ribbon_size(current_size if current_size in SIZES else "standard")
