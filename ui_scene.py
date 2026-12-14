"""Scene tree and a shared docked/floating scanner pose editor."""

from i18n import tr
from path_point_edit import fixed_xyz_angles, fixed_xyz_quaternion, path_point_pose
from ui_theme import load_icon
from reachability_repair import candidate_records_for_state
from ui_viewpoints import (
    InspectableFrame, ViewpointInspector, candidate_face_label, candidate_label, viewpoint_frame,
)
from viewpoints import calculate_viewpoint_pose, group_viewpoint_records


LAYER_GROUPS = (
    ("workpiece", "bounding-box", ("model", "workpiece_coordinate_system")),
    ("scan", "layers", ("face_centers", "normal_lines", "all_viewpoints", "obb_boxes")),
    ("results", "path", ("optimal_viewpoints", "planned_path", "sensor_volumes")),
)
LAYER_ICONS = {
    "model": "bounding-box", "workpiece_coordinate_system": "axes", "face_centers": "centers",
    "normal_lines": "normals", "all_viewpoints": "viewpoints", "obb_boxes": "bounding-box",
    "optimal_viewpoints": "optimize", "planned_path": "path", "sensor_volumes": "sensor",
}


def available_layers(state):
    return {
        "model": state.current_shape is not None,
        "workpiece_coordinate_system": state.current_shape is not None,
        "face_centers": bool(state.face_centers),
        "normal_lines": bool(state.face_centers and state.center_view_points),
        "all_viewpoints": bool(state.center_view_points or state.view_points),
        "optimal_viewpoints": bool(state.optimal_viewpoints),
        "planned_path": bool(state.optimal_path),
        "sensor_volumes": bool(state.sensor_volumes_list),
        "obb_boxes": bool(state.face_obbs),
    }


def _exec(widget, *args):
    return (getattr(widget, "exec", None) or widget.exec_)(*args)


class PathPointEditor:
    def __init__(self, core, widgets, window, apply_pose, show_preview, is_busy):
        self.widgets = widgets
        self.apply_pose = apply_pose
        self.show_preview = show_preview
        self.is_busy = is_busy
        self.token = None
        self.label = ""
        self.baseline = None
        self.displayed = None

        class PropertiesDock(widgets.QDockWidget):
            def closeEvent(dock, event):
                if self.resolve_draft():
                    super().closeEvent(event)
                else:
                    event.ignore()

        self.dock = PropertiesDock(window)
        self.dock.setObjectName("PathPointPropertiesDock")
        self.dock.setAllowedAreas(core.Qt.RightDockWidgetArea)
        panel = widgets.QWidget(self.dock)
        panel.setObjectName("PathPointForm")
        panel.setMinimumWidth(294)
        layout = widgets.QVBoxLayout(panel)
        layout.setContentsMargins(10, 10, 10, 10)
        self.reference = widgets.QLabel(panel)
        self.reference.setObjectName("PathPointReference")
        self.reference.setWordWrap(True)
        layout.addWidget(self.reference)
        self.groups = []
        self.steps = []
        self.fields = []
        self.step_labels = []
        for offset, axes in enumerate((("X", "Y", "Z"), ("Rx", "Ry", "Rz"))):
            box = widgets.QGroupBox(panel)
            grid = widgets.QGridLayout(box)
            grid.setContentsMargins(6, 6, 6, 6)
            grid.setHorizontalSpacing(4)
            step = widgets.QComboBox(box)
            step.setObjectName("PathPointStep" + ("Position" if offset == 0 else "Orientation"))
            for amount in (0.01, 0.1, 1.0):
                step.addItem("{:g}".format(amount), amount)
            step.setCurrentIndex(1)
            self.steps.append(step)
            self.groups.append(box)
            for column, axis in enumerate(axes):
                field = widgets.QDoubleSpinBox(box)
                field.setObjectName("PathPoint" + axis)
                field.setProperty("pathPointSpin", True)
                field.setDecimals(3)
                limit = 1e100 if offset == 0 else 360.0
                field.setRange(-limit, limit)
                field.setMinimumWidth(84)
                field.setSizePolicy(widgets.QSizePolicy.Ignored, widgets.QSizePolicy.Fixed)
                field.setSingleStep(0.1)
                field.valueChanged.connect(self._queue_preview)
                field.lineEdit().textEdited.connect(self._queue_preview)
                grid.addWidget(widgets.QLabel(axis, box), 0, column)
                grid.addWidget(field, 1, column)
                grid.setColumnStretch(column, 1)
                self.fields.append(field)
            step_label = widgets.QLabel(box)
            self.step_labels.append(step_label)
            grid.addWidget(step_label, 2, 0)
            grid.addWidget(step, 2, 1, 1, 2)
            step.currentIndexChanged.connect(lambda _, group=offset: self._update_step(group))
            layout.addWidget(box)
        self.message = widgets.QLabel(panel)
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        layout.addStretch()
        line = widgets.QFrame(panel)
        line.setObjectName("PathPointFooterDivider")
        line.setFrameShape(widgets.QFrame.HLine)
        layout.addWidget(line)
        buttons = widgets.QDialogButtonBox(widgets.QDialogButtonBox.Reset | widgets.QDialogButtonBox.Apply)
        self.reset_button = buttons.button(widgets.QDialogButtonBox.Reset)
        self.apply_button = buttons.button(widgets.QDialogButtonBox.Apply)
        self.apply_button.setObjectName("ApplyPathPoint")
        self.reset_button.clicked.connect(self.reset)
        self.apply_button.clicked.connect(self.apply)
        self.reset_button.setMinimumWidth(88)
        self.apply_button.setMinimumWidth(88)
        layout.addWidget(buttons)
        self.dock.setWidget(panel)
        window.addDockWidget(core.Qt.RightDockWidgetArea, self.dock)
        self.timer = core.QTimer(panel)
        self.timer.setSingleShot(True)
        self.timer.setInterval(35)
        self.timer.timeout.connect(self._preview)
        self.dock.visibilityChanged.connect(self._visibility_changed)
        self.error = None
        self.retranslate()
        self.clear()

    def _update_step(self, group):
        for field in self.fields[3 * group:3 * group + 3]:
            field.setSingleStep(self.steps[group].currentData())

    def retranslate(self):
        self._update_title()
        self.reference.setText(tr("scene.pose.frame"))
        self.groups[0].setTitle(tr("scene.pose.position"))
        self.groups[1].setTitle(tr("scene.pose.orientation"))
        for label in self.step_labels:
            label.setText(tr("scene.pose.step"))
        self.reset_button.setText(tr("scene.pose.reset"))
        self.apply_button.setText(tr("scene.pose.apply"))
        self._update_controls()

    def _update_title(self):
        self.dock.setWindowTitle(tr("scene.properties.point", point=self.label) if self.label else
                                 tr("scene.properties"))

    def load(self, token, label, pose):
        self.token = token
        self.set_label(label)
        self.baseline = pose
        self.reset()

    def set_label(self, label):
        self.label = label
        self._update_title()

    def clear(self):
        self.token = self.baseline = self.displayed = None
        self.label = ""
        self._update_title()
        for field in self.fields:
            previous = field.blockSignals(True)
            field.clear()
            field.blockSignals(previous)
        self.error = None
        self.timer.stop()
        self.dock.hide()
        self._update_controls()

    def reset(self):
        self.timer.stop()
        self.error = None
        coordinates, orientation = self.baseline
        self.angles = fixed_xyz_angles(orientation) if orientation is not None else (0.0,) * 3
        for index, (field, value) in enumerate(zip(self.fields, (*coordinates, *self.angles))):
            previous = field.blockSignals(True)
            field.setValue(value)
            if index >= 3 and orientation is None:
                field.clear()
            field.setToolTip(field.text())
            field.blockSignals(previous)
        self.displayed = tuple(field.value() for field in self.fields)
        self._preview()

    def _editable(self):
        return self.baseline is not None and self.baseline[1] is not None

    def dirty(self):
        return self._editable() and any(
            not field.hasAcceptableInput() or field.value() != previous
            for field, previous in zip(self.fields, self.displayed))

    def draft(self):
        if not self.dirty() or any(not field.hasAcceptableInput() for field in self.fields):
            return None
        values = tuple(field.value() for field in self.fields)
        coordinates, orientation = self.baseline
        position = tuple(original if value == previous else value
                         for original, value, previous in zip(coordinates, values, self.displayed))
        pose = orientation
        if values[3:] != self.displayed[3:]:
            angles = tuple(original if value == previous else value for original, value, previous
                           in zip(self.angles, values[3:], self.displayed[3:]))
            pose = fixed_xyz_quaternion(angles)
        return position, pose

    def _queue_preview(self):
        self.error = None
        for field in self.fields:
            field.setToolTip(field.text())
        self._update_controls()
        self.timer.start()

    def _preview(self):
        self._update_controls()
        self.show_preview()

    def _visibility_changed(self, visible):
        self._preview()

    def _update_controls(self):
        editable = self._editable()
        for field in self.fields:
            field.setReadOnly(not editable)
        for step in self.steps:
            step.setEnabled(editable)
        dirty = self.dirty()
        busy = self.is_busy()
        self.reset_button.setEnabled(dirty)
        self.apply_button.setEnabled(dirty and self.draft() is not None and not busy)
        message = self.error or ""
        if self.baseline is None:
            message = tr("scene.pose.select")
        elif not editable:
            message = tr("scene.pose.missing")
        elif dirty and busy:
            message = tr("workstation.busy")
        self.message.setText(message)

    def apply(self):
        if self.is_busy():
            self._update_controls()
            return False
        draft = self.draft()
        if draft is None:
            return not self.dirty()
        try:
            self.apply_pose(self.token, *draft)
        except ValueError as exc:
            self.error = str(exc)
            self._update_controls()
            return False
        return True

    def resolve_draft(self):
        if not self.dirty():
            return True
        message_box = self.widgets.QMessageBox
        box = message_box(self.dock)
        box.setWindowTitle(tr("scene.properties"))
        box.setText(tr("scene.pose.draft"))
        apply = box.addButton(tr("scene.pose.apply"), message_box.AcceptRole)
        apply.setEnabled(not self.is_busy() and self.draft() is not None)
        discard = box.addButton(tr("scene.pose.discard"), message_box.DestructiveRole)
        back = box.addButton(tr("scene.pose.back"), message_box.RejectRole)
        box.setDefaultButton(back)
        _exec(box)
        if box.clickedButton() is apply:
            return self.apply()
        if box.clickedButton() is discard:
            self.reset()
            return True
        return False


class SceneTree:
    def __init__(self, core, gui, widgets, window, set_visibility, set_point_visibility,
                 apply_pose, draw_overlay, locate_point, is_busy, draw_viewpoint_overlay=None,
                 *, reverse_path_action):
        self.qt = core.Qt
        self.widgets = widgets
        self.window = window
        self.set_visibility = set_visibility
        self.set_point_visibility = set_point_visibility
        self.draw_overlay = draw_overlay
        self.locate_point = locate_point
        self.reverse_path_action = reverse_path_action
        self.state = None
        self.identity = None
        self.route = ()
        self.selected = None
        self.frame_role = int(core.Qt.UserRole) + 1
        self.frame_items = {}
        self.frame_identity = None
        self.frame_groups = {}
        self.marked_frames = set()
        self.frames = None

        class Tree(widgets.QTreeWidget):
            def drawBranches(tree, painter, rect, index):
                super().drawBranches(painter, rect, index)
                indentation = tree.indentation()
                x = rect.right() - indentation // 2
                painter.save()
                painter.setPen(tree.palette().color(gui.QPalette.Midlight))
                parent = index.parent()
                item = tree.itemFromIndex(index)
                if parent.isValid() and not item.childCount():
                    center = rect.center().y()
                    painter.drawLine(x, rect.top(), x, center)
                    painter.drawLine(x, center, rect.right(), center)
                    if index.row() + 1 < tree.model().rowCount(parent):
                        painter.drawLine(x, center, x, rect.bottom())
                while parent.parent().isValid():
                    x -= indentation
                    if parent.row() + 1 < tree.model().rowCount(parent.parent()):
                        painter.drawLine(x, rect.top(), x, rect.bottom())
                    parent = parent.parent()
                painter.restore()

            def _eye_hit(tree, event):
                return event.button() == core.Qt.LeftButton and tree.columnAt(event.pos().x()) == 1

            def mousePressEvent(tree, event):
                if not tree._eye_hit(event) and event.button() != core.Qt.RightButton:
                    super().mousePressEvent(event)

            def mouseReleaseEvent(tree, event):
                if tree._eye_hit(event):
                    self._toggle(tree.itemAt(event.pos()))
                else:
                    super().mouseReleaseEvent(event)

            def mouseDoubleClickEvent(tree, event):
                if not tree._eye_hit(event):
                    super().mouseDoubleClickEvent(event)

            def keyPressEvent(tree, event):
                if event.key() == core.Qt.Key_Space:
                    self._toggle(tree.currentItem())
                elif event.key() in (core.Qt.Key_Return, core.Qt.Key_Enter):
                    self._inspect(tree.currentItem())
                else:
                    super().keyPressEvent(event)

        class EyeDelegate(widgets.QStyledItemDelegate):
            def paint(delegate, painter, option, index):
                super().paint(painter, option, index)
                visibility = index.data(core.Qt.UserRole)
                if visibility is None:
                    return
                painter.save()
                painter.setRenderHint(gui.QPainter.Antialiasing)
                hidden = visibility in ("hidden", "group_hidden")
                role = (gui.QPalette.HighlightedText if option.state & widgets.QStyle.State_Selected else
                        gui.QPalette.Text if hidden else gui.QPalette.Link)
                color = option.palette.color(role)
                if hidden:
                    color.setAlpha(165)
                painter.setPen(gui.QPen(color, 1.35))
                painter.translate(option.rect.center())
                outline = gui.QPainterPath(core.QPointF(-8, 0))
                outline.cubicTo(-4, -6, 4, -6, 8, 0)
                outline.cubicTo(4, 6, -4, 6, -8, 0)
                painter.drawPath(outline)
                painter.drawEllipse(core.QPointF(0, 0), 1.8, 1.8)
                if hidden:
                    painter.drawLine(core.QPointF(-7, 5), core.QPointF(7, -5))
                elif visibility == "mixed":
                    painter.drawLine(core.QPointF(-4, 6), core.QPointF(4, 6))
                painter.restore()

        self.dock = widgets.QDockWidget(window)
        self.dock.setObjectName("SceneTreeDock")
        self.dock.setAllowedAreas(core.Qt.LeftDockWidgetArea | core.Qt.RightDockWidgetArea)
        panel = widgets.QWidget(self.dock)
        layout = widgets.QVBoxLayout(panel)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(5)
        tools = widgets.QHBoxLayout()
        self.search = widgets.QLineEdit(panel)
        self.search.setObjectName("SceneTreeSearch")
        self.search.setClearButtonEnabled(True)
        self.search.addAction(load_icon(gui, "search"), widgets.QLineEdit.LeadingPosition)
        self.visible_filter = widgets.QToolButton(panel)
        self.visible_filter.setObjectName("SceneTreeVisibleOnly")
        self.visible_filter.setCheckable(True)
        self.visible_filter.setIcon(load_icon(gui, "filter"))
        self.visible_filter.setIconSize(core.QSize(17, 17))
        self.visible_filter.setFixedWidth(30)
        tools.addWidget(self.search, 1)
        tools.addWidget(self.visible_filter)
        layout.addLayout(tools)
        self.tree = Tree(panel)
        self.tree.setObjectName("SceneTree")
        self.tree.setColumnCount(2)
        self.tree.setIndentation(15)
        self.tree.setIconSize(core.QSize(16, 16))
        self.tree.setUniformRowHeights(True)
        self.tree.setContextMenuPolicy(core.Qt.CustomContextMenu)
        header = self.tree.header()
        header.setObjectName("SceneTreeColumns")
        header.setStretchLastSection(False)
        header.setSectionResizeMode(0, widgets.QHeaderView.Stretch)
        header.setSectionResizeMode(1, widgets.QHeaderView.Fixed)
        header.resizeSection(1, 52)
        self.tree.headerItem().setTextAlignment(1, core.Qt.AlignCenter)
        self.tree.setItemDelegateForColumn(1, EyeDelegate(self.tree))
        layout.addWidget(self.tree)
        self.empty = widgets.QLabel(panel)
        layout.addWidget(self.empty)
        self.empty.hide()
        self.dock.setWidget(panel)
        window.addDockWidget(core.Qt.LeftDockWidgetArea, self.dock)
        self.editor = PathPointEditor(core, widgets, window, apply_pose, self.refresh_overlay, is_busy)

        self.root = widgets.QTreeWidgetItem(self.tree)
        self.root.setIcon(0, load_icon(gui, "workstation-new"))
        self.root.setExpanded(True)
        self.groups = {}
        self.layers = {}
        self.points = {}
        self.point_icon = load_icon(gui, "path-point")
        self.optimal_icon = load_icon(gui, LAYER_ICONS["optimal_viewpoints"])
        for group, icon, layers in LAYER_GROUPS:
            parent = widgets.QTreeWidgetItem(self.root)
            parent.setExpanded(True)
            parent.setIcon(0, load_icon(gui, icon))
            font = parent.font(0)
            font.setBold(True)
            parent.setFont(0, font)
            self.groups[group] = parent
            for name in layers:
                item = widgets.QTreeWidgetItem(parent)
                item.setData(0, core.Qt.UserRole, name)
                icon = self.optimal_icon if name == "optimal_viewpoints" else load_icon(gui, LAYER_ICONS[name])
                item.setIcon(0, icon)
                self.layers[name] = item

        self.search.textChanged.connect(self._filter)
        self.visible_filter.toggled.connect(self._filter)
        self.tree.currentItemChanged.connect(self._select)
        self.tree.itemDoubleClicked.connect(lambda item, col: self._inspect(item) if col == 0 else None)
        self.tree.customContextMenuRequested.connect(self._menu)
        if draw_viewpoint_overlay is not None:
            self.frames = ViewpointInspector(core, widgets, window, draw_viewpoint_overlay,
                                             self._mark_frame_items)
        self.retranslate()

    def retranslate(self):
        self.dock.setWindowTitle(tr("scene.title"))
        self.search.setPlaceholderText(tr("scene.search"))
        self.search.setAccessibleName(tr("scene.search"))
        self.visible_filter.setToolTip(tr("scene.visible_only"))
        self.visible_filter.setAccessibleName(tr("scene.visible_only"))
        self.tree.setHeaderLabels([tr("scene.columns.name"), tr("scene.columns.visible")])
        self.empty.setText(tr("scene.no_matches"))
        self.root.setText(0, tr("scene.root"))
        for name, item in self.groups.items():
            item.setText(0, tr("scene.group." + name))
        for name, item in self.layers.items():
            item.setText(0, tr("scene.layer." + name, tr("layer.short." + name)))
            item.setToolTip(0, tr("layer." + name))
        if self.route:
            self.layers["optimal_viewpoints"].setText(0, tr("scene.path_points", count=len(self.route)))
        self.editor.retranslate()
        if self.frames is not None:
            self.frames.retranslate()
            if self.state is not None:
                self._sync_frames(self.state, retranslate=True)
        if self.state is not None:
            self.sync(self.state)

    def _set_eye(self, item, visibility):
        item.setData(1, self.qt.UserRole, visibility)
        description = tr("scene.eye." + visibility) if visibility else ""
        item.setToolTip(1, description)
        item.setData(1, self.qt.AccessibleTextRole, description)

    def sync(self, state):
        self.state = state
        identity = (state.workstation_id, state.viewpoint_generation, id(state.optimal_viewpoints))
        route = tuple(state.optimal_path)
        self.reverse_path_action.setEnabled(len(route) >= 2)
        previous_identity = self.identity
        if identity != previous_identity or route != self.route:
            self.identity, self.route = identity, route
            blocked = self.tree.blockSignals(True)
            try:
                if identity != previous_identity or self.selected not in route:
                    self.selected = None
                    self.editor.clear()
                parent = self.layers["optimal_viewpoints"]
                was_expanded = parent.isExpanded() or not self.points
                parent.takeChildren()
                self.points.clear()
                parent.setText(0, tr("scene.path_points", count=len(route)) if route else
                               tr("layer.short.optimal_viewpoints"))
                parent.setIcon(0, self.point_icon if route else self.optimal_icon)
                for order, index in enumerate(route, 1):
                    item = self.widgets.QTreeWidgetItem(parent, ["P{:03d}".format(order)])
                    item.setData(0, self.qt.UserRole, index)
                    item.setIcon(0, self.point_icon)
                    self.points[index] = item
                parent.setExpanded(was_expanded)
                self.tree.setCurrentItem(self.points.get(self.selected))
            finally:
                self.tree.blockSignals(blocked)
        for key, available in available_layers(state).items():
            item = self.layers[key]
            item.setDisabled(not available)
            visible = getattr(state, "show_" + key)
            mixed = key == "optimal_viewpoints" and any(i in state.hidden_path_points for i in route)
            visibility = ("mixed" if mixed else "visible") if visible else "hidden"
            self._set_eye(item, visibility if available else None)
        for index, item in self.points.items():
            if not state.show_optimal_viewpoints:
                visibility = "group_hidden"
            else:
                visibility = "hidden" if index in state.hidden_path_points else "visible"
            self._set_eye(item, visibility)
        if self.frames is not None:
            self._sync_frames(state)
            self.frames.sync_scores(state, self.frame_groups)
        self._filter()
        if self.editor.token is not None:
            pose = path_point_pose(state, self.selected)
            label = self.points[self.selected].text(0)
            if pose != self.editor.baseline:
                self.editor.load((*identity, self.selected), label, pose)
            elif label != self.editor.label:
                self.editor.set_label(label)
        self.editor._update_controls()

    def _sync_frames(self, state, retranslate=False):
        identity = (state.workstation_id, id(state.current_shape), id(state.face_centers),
                    id(state.viewpoint_records), id(state.center_viewpoint_records),
                    len(state.face_centers), len(state.view_points))
        if self.frame_identity == identity and not retranslate:
            return
        same_batch = self.frame_identity == identity
        candidate_layer = self.layers["all_viewpoints"]
        current = self.tree.currentItem()
        current_key = current.data(0, self.frame_role) if same_batch and current is not None else None
        expanded = set()
        if same_batch:
            expanded = {child.data(0, self.frame_role) for child in
                        (candidate_layer.child(i) for i in range(candidate_layer.childCount()))
                        if child.isExpanded()}
        self.frame_identity = identity
        self.frame_groups = group_viewpoint_records(candidate_records_for_state(state))
        self.frame_items.clear()
        self.marked_frames.clear()
        frames = {}
        blocked = self.tree.blockSignals(True)
        try:
            for name in ("face_centers", "all_viewpoints"):
                self.layers[name].takeChildren()

            def add_frame(key, item, frame):
                item.setData(0, self.frame_role, key)
                item.setToolTip(0, frame.name)
                self.frame_items[key] = item
                frames[key] = frame

            workpiece = self.layers["workpiece_coordinate_system"]
            workpiece.setData(0, self.frame_role, None)
            if state.current_shape is not None:
                add_frame(("workpiece",), workpiece,
                          InspectableFrame(workpiece.text(0), (0, 0, 0), (1, 0, 0, 0)))

            for index, (center, normal) in enumerate(zip(state.face_centers, state.face_normals)):
                label = tr("viewpoints.tree.face_center", index=index + 1)
                frame = viewpoint_frame(label, center, calculate_viewpoint_pose(center, normal))
                item = self.widgets.QTreeWidgetItem(self.layers["face_centers"], [label])
                item.setIcon(0, self.layers["face_centers"].icon(0))
                if frame is not None:
                    add_frame(("face", index), item, frame)

            for index, records in sorted(self.frame_groups.items()):
                label = candidate_face_label(index)
                parent = self.widgets.QTreeWidgetItem(candidate_layer, [label])
                group_key = "group", index
                parent.setData(0, self.frame_role, group_key)
                parent.setExpanded(group_key in expanded)
                if current_key == group_key:
                    self.tree.setCurrentItem(parent)
                for record in records:
                    name = candidate_label(record.candidate_index)
                    item = self.widgets.QTreeWidgetItem(parent, [name])
                    item.setIcon(0, self.layers["all_viewpoints"].icon(0))
                    frame = viewpoint_frame(f"{label} · {name}", record.point, record.pose)
                    if frame is not None:
                        add_frame(("candidate", index, record.candidate_index), item, frame)
            if current_key in self.frame_items:
                self.tree.setCurrentItem(self.frame_items[current_key])
        finally:
            self.tree.blockSignals(blocked)
        self.frames.clear_frames(frames, keep_selection=same_batch)

    def _mark_frame_items(self):
        if self.frames is None:
            return
        first, second = self.frames.keys()
        current = {key for key in (first, second) if key is not None}
        for key in current | self.marked_frames:
            item = self.frame_items.get(key)
            if item is None:
                continue
            label = self.frames.frames[key].name
            if key[0] == "candidate":
                label = candidate_label(key[2])
            letters = ("A" if key == first else "") + ("B" if key == second else "")
            item.setText(0, f"[{letters}] {label}" if letters else label)
        self.marked_frames = current

    def _select_scoring_face(self, key):
        if self.frames is not None and key and key[0] in ("face", "group", "candidate"):
            self.frames.select_face(key[1], key[2] if key[0] == "candidate" else None)

    def _filter(self):
        needle = self.search.text().strip().casefold()
        only_visible = self.visible_filter.isChecked()
        face_number = None
        if needle.isdecimal():
            face_number = int(needle[:12])
            needle = "p{:03d}".format(face_number)

        def show(item, ancestor_matches=False):
            key = item.data(0, self.frame_role)
            number_matches = key and len(key) > 1 and face_number == key[1] + 1
            matched = ancestor_matches or not needle or number_matches or needle in item.text(0).casefold()
            subtrees = [show(item.child(i), matched) for i in range(item.childCount())]
            if item.childCount() and item.data(0, self.qt.UserRole) is None:
                visible = any(subtrees)
            else:
                eye = item.data(1, self.qt.UserRole)
                if key and key[0] in ("face", "candidate"):
                    layer = "face_centers" if key[0] == "face" else "all_viewpoints"
                    eye = self.layers[layer].data(1, self.qt.UserRole)
                visible = (matched and (not only_visible or eye in ("visible", "mixed"))) or any(subtrees)
            item.setHidden(not visible)
            if needle and any(subtrees):
                item.setExpanded(True)
            return visible

        expanded = self.tree.blockSignals(True)
        try:
            found = show(self.root)
            self.empty.setVisible(not found)
            selected = self.points.get(self.selected)
            if selected is not None and not selected.isHidden():
                self.tree.setCurrentItem(selected)
        finally:
            self.tree.blockSignals(expanded)

    def _toggle(self, item):
        if item is None or item.isDisabled() or self.state is None:
            return
        key = item.data(0, self.qt.UserRole)
        if isinstance(key, str):
            self.set_visibility(key, not getattr(self.state, "show_" + key))
        elif isinstance(key, int) and self.state.show_optimal_viewpoints:
            self.set_point_visibility(key, key in self.state.hidden_path_points)

    def _select(self, item, previous):
        value = item.data(0, self.qt.UserRole) if item is not None else None
        index = value if isinstance(value, int) else None
        if index == self.selected:
            self._select_scoring_face(item.data(0, self.frame_role) if item is not None else None)
            return
        if not self.editor.resolve_draft():
            blocked = self.tree.blockSignals(True)
            self.tree.setCurrentItem(previous)
            self.tree.blockSignals(blocked)
            return
        self.selected = index
        if index is None:
            self.editor.clear()
        elif self.editor.dock.isVisible():
            self._load_editor()
        else:
            self.editor.clear()
        self.refresh_overlay()
        self._select_scoring_face(item.data(0, self.frame_role) if item is not None else None)

    def _load_editor(self):
        item = self.points[self.selected]
        token = (*self.identity, self.selected)
        if self.editor.token != token:
            self.editor.load(token, item.text(0), path_point_pose(self.state, self.selected))

    def _inspect(self, item, floating=False):
        key = item.data(0, self.frame_role) if item is not None else None
        if self.frames is not None and key:
            self._select_scoring_face(key)
            dock = self.frames.score_dock if key[0] != "workpiece" else self.frames.pose_dock
            dock.show()
            dock.raise_()
            return
        index = item.data(0, self.qt.UserRole) if item is not None else None
        if not isinstance(index, int):
            return
        self.tree.setCurrentItem(item)
        if self.selected != index:
            return
        self._load_editor()
        dock = self.editor.dock
        dock.setFloating(floating)
        dock.show()
        dock.raise_()
        if not floating:
            self.window.resizeDocks([dock], [298], self.qt.Horizontal)

    def _menu(self, location):
        item = self.tree.itemAt(location)
        if item is self.layers["planned_path"] and not item.isDisabled():
            menu = self.widgets.QMenu(self.tree)
            menu.addAction(self.reverse_path_action)
            _exec(menu, self.tree.viewport().mapToGlobal(location))
            menu.deleteLater()
            return
        key = item.data(0, self.frame_role) if item is not None else None
        if self.frames is not None and key:
            menu = self.widgets.QMenu(self.tree)
            reference = menu.addAction(tr("viewpoints.pose.set_reference")) if key in self.frames.frames else None
            target = menu.addAction(tr("viewpoints.pose.set_target")) if key in self.frames.frames else None
            score = menu.addAction(tr("viewpoints.score.title")) if key[0] != "workpiece" else None
            action = (getattr(menu, "exec", None) or menu.exec_)(self.tree.viewport().mapToGlobal(location))
            if action is not None:
                if action is reference or action is target:
                    self.frames.set_frame("A" if action is reference else "B", key)
                elif action is score:
                    self._inspect(item)
            menu.deleteLater()
            return
        index = item.data(0, self.qt.UserRole) if item is not None else None
        if not isinstance(index, int):
            return
        self.tree.setCurrentItem(item)
        if self.selected != index:
            return
        menu = self.widgets.QMenu(self.tree)
        inspect = menu.addAction(tr("scene.menu.properties"))
        locate = menu.addAction(tr("scene.menu.locate"))
        floating = menu.addAction(tr("scene.menu.float"))
        action = (getattr(menu, "exec", None) or menu.exec_)(self.tree.viewport().mapToGlobal(location))
        if self.points.get(index) is item:
            if action in (inspect, floating):
                self._inspect(item, floating=action is floating)
            elif action is locate:
                self.locate_point(index)
        menu.deleteLater()

    def refresh_overlay(self):
        if self.state is not None:
            draft = self.editor.draft() if self.editor.dock.isVisible() else None
            self.draw_overlay(self.selected, draft)
