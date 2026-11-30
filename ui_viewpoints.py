"""Viewpoint parameters and inspection docks for the CAD scene."""

from dataclasses import dataclass

import numpy as np

from config import MAX_TILTED_VIEWPOINTS, ViewpointParameters
from i18n import tr
from path_point_edit import fixed_xyz_angles, valid_orientation
from pose_transform import quaternion_to_rotation, rotation_to_quaternion
from viewpoints import rank_viewpoints


def configure_viewpoint_parameters(widgets, parent, parameters):
    dialog = widgets.QDialog(parent)
    dialog.setObjectName("ViewpointParametersDialog")
    dialog.setWindowTitle(tr("action.configure_viewpoints"))
    layout = widgets.QFormLayout(dialog)
    count = widgets.QSpinBox(dialog)
    count.setObjectName("TiltedViewpointCount")
    count.setRange(0, MAX_TILTED_VIEWPOINTS)
    zenith = widgets.QDoubleSpinBox(dialog)
    zenith.setObjectName("ViewpointZenith")
    azimuth = widgets.QDoubleSpinBox(dialog)
    azimuth.setObjectName("ViewpointAzimuthStart")
    for field, maximum in ((zenith, 89.9), (azimuth, 359.9)):
        field.setDecimals(1)
        field.setRange(0, maximum)
        field.setSuffix("°")
    step = widgets.QLabel(dialog)
    layout.addRow(tr("viewpoints.settings.count"), count)
    layout.addRow(tr("viewpoints.settings.zenith"), zenith)
    layout.addRow(tr("viewpoints.settings.azimuth"), azimuth)
    layout.addRow(tr("viewpoints.settings.step"), step)
    hint = widgets.QLabel(tr("viewpoints.settings.hint"), dialog)
    hint.setWordWrap(True)
    layout.addRow(hint)

    def update_count(value):
        zenith.setMinimum(0.1 if value else 0.0)
        zenith.setEnabled(bool(value))
        azimuth.setEnabled(bool(value))
        step.setText(f"{360 / value:.2f}°" if value else "—")

    def load(values):
        count.setValue(values.num_candidates)
        update_count(count.value())
        zenith.setValue(values.zenith_deg)
        azimuth.setValue(values.azimuth_start_deg)

    count.valueChanged.connect(update_count)
    load(parameters)
    buttons = widgets.QDialogButtonBox.Save | widgets.QDialogButtonBox.Cancel | widgets.QDialogButtonBox.RestoreDefaults
    actions = widgets.QDialogButtonBox(buttons, parent=dialog)
    actions.button(widgets.QDialogButtonBox.Save).setText(tr("common.save"))
    actions.button(widgets.QDialogButtonBox.Cancel).setText(tr("common.cancel"))
    actions.button(widgets.QDialogButtonBox.RestoreDefaults).setText(tr("viewpoints.settings.defaults"))
    actions.accepted.connect(dialog.accept)
    actions.rejected.connect(dialog.reject)
    actions.button(widgets.QDialogButtonBox.RestoreDefaults).clicked.connect(lambda: load(ViewpointParameters()))
    layout.addRow(actions)
    if (getattr(dialog, "exec", None) or dialog.exec_)() == widgets.QDialog.Accepted:
        return ViewpointParameters(count.value(), zenith.value(), azimuth.value())
    return None


@dataclass(frozen=True)
class InspectableFrame:
    name: str
    point: tuple
    orientation: tuple

    def matrix(self):
        matrix = np.eye(4)
        matrix[:3, :3] = quaternion_to_rotation(self.orientation)
        matrix[:3, 3] = self.point
        return matrix


def relative_frame_pose(reference, target):
    return np.linalg.solve(reference.matrix(), target.matrix())


def candidate_label(index):
    return tr("viewpoints.tree.center") if index == 0 else tr("viewpoints.tree.tilted", index=index)


class ViewpointInspector:
    def __init__(self, core, widgets, window, draw_overlay, refresh_badges):
        self.widgets = widgets
        self.draw_overlay = draw_overlay
        self.refresh_badges = refresh_badges
        self.frames = {}
        self.frame_keys = [None]
        self.frame_indices = {}
        self.groups = {}
        self.state = None
        self.face_index = None
        self.result = None
        self.samples = ()
        self.scores = []

        self.pose_dock = widgets.QDockWidget(window)
        self.pose_dock.setObjectName("RelativeViewpointPoseDock")
        panel = widgets.QWidget(self.pose_dock)
        layout = widgets.QVBoxLayout(panel)
        form = widgets.QFormLayout()
        self.a_label, self.b_label = widgets.QLabel(panel), widgets.QLabel(panel)
        self.a, self.b = widgets.QComboBox(panel), widgets.QComboBox(panel)
        for label, combo, name in ((self.a_label, self.a, "ReferenceFrame"),
                                   (self.b_label, self.b, "TargetFrame")):
            label.setBuddy(combo)
            combo.setObjectName(name)
            combo.setMinimumContentsLength(13)
            combo.setSizeAdjustPolicy(widgets.QComboBox.AdjustToMinimumContentsLengthWithIcon)
            form.addRow(label, combo)
            combo.currentIndexChanged.connect(self._update_pose)
        layout.addLayout(form)
        self.swap = widgets.QPushButton(panel)
        self.swap.clicked.connect(self._swap)
        layout.addWidget(self.swap)
        self.pose_heading = widgets.QLabel(panel)
        layout.addWidget(self.pose_heading)
        self.pose_text = widgets.QLabel(panel)
        self.pose_text.setTextInteractionFlags(core.Qt.TextSelectableByMouse)
        layout.addWidget(self.pose_text)
        self.copy = widgets.QPushButton(panel)
        self.copy.clicked.connect(self._copy_matrix)
        layout.addWidget(self.copy)
        layout.addStretch(1)
        self.pose_dock.setWidget(panel)

        self.score_dock = widgets.QDockWidget(window)
        self.score_dock.setObjectName("ViewpointScoresDock")
        scores_panel = widgets.QWidget(self.score_dock)
        scores_layout = widgets.QVBoxLayout(scores_panel)
        self.score_heading = widgets.QLabel(scores_panel)
        self.score_heading.setWordWrap(True)
        scores_layout.addWidget(self.score_heading)
        self.show_samples = widgets.QCheckBox(scores_panel)
        self.show_samples.toggled.connect(self.redraw)
        scores_layout.addWidget(self.show_samples)
        self.ranking = widgets.QTreeWidget(scores_panel)
        self.ranking.setObjectName("ViewpointScoreRanking")
        self.ranking.setColumnCount(2)
        self.ranking.setRootIsDecorated(False)
        self.ranking.header().setSectionResizeMode(0, widgets.QHeaderView.Stretch)
        self.ranking.header().setSectionResizeMode(1, widgets.QHeaderView.ResizeToContents)
        self.ranking.currentItemChanged.connect(self._update_distances)
        scores_layout.addWidget(self.ranking, 1)
        self.details = widgets.QTableWidget(0, 3, scores_panel)
        self.details.setObjectName("ViewpointScoreDetails")
        self.details.verticalHeader().hide()
        self.details.horizontalHeader().setSectionResizeMode(widgets.QHeaderView.Stretch)
        self.details.horizontalHeader().setSectionResizeMode(0, widgets.QHeaderView.ResizeToContents)
        self.details.setEditTriggers(widgets.QAbstractItemView.NoEditTriggers)
        scores_layout.addWidget(self.details, 2)
        self.score_dock.setWidget(scores_panel)

        for dock in (self.pose_dock, self.score_dock):
            window.addDockWidget(core.Qt.RightDockWidgetArea, dock)
            dock.visibilityChanged.connect(self.redraw)
            dock.hide()
        self.retranslate()
        self.clear_frames({})

    def retranslate(self):
        self.pose_dock.setWindowTitle(tr("viewpoints.pose.title"))
        self.score_dock.setWindowTitle(tr("viewpoints.score.title"))
        self.a_label.setText(tr("viewpoints.pose.reference"))
        self.b_label.setText(tr("viewpoints.pose.target"))
        self.swap.setText(tr("viewpoints.pose.swap"))
        self.copy.setText(tr("viewpoints.pose.copy"))
        self.pose_heading.setText(tr("viewpoints.pose.result"))
        self.show_samples.setText(tr("viewpoints.score.show_samples"))
        self.ranking.setHeaderLabels([tr("viewpoints.score.candidate"), tr("viewpoints.score.total")])
        self.details.setHorizontalHeaderLabels([tr("viewpoints.score.sample"), tr("viewpoints.score.distance"),
                                                 tr("viewpoints.score.deviation")])
        for combo in (self.a, self.b):
            if combo.count():
                combo.setItemText(0, tr("viewpoints.pose.placeholder"))
        self._update_pose()
        self._refresh_ranking()

    def keys(self):
        return tuple(self.frame_keys[combo.currentIndex()] if combo.currentIndex() >= 0 else None
                     for combo in (self.a, self.b))

    def clear_frames(self, frames, *, keep_selection=False):
        previous = self.keys() if keep_selection else (None, None)
        self.frames = frames
        self.frame_keys = [None, *frames]
        self.frame_indices = {key: index for index, key in enumerate(self.frame_keys)}
        for combo, selected in zip((self.a, self.b), previous):
            blocked = combo.blockSignals(True)
            combo.clear()
            combo.addItem(tr("viewpoints.pose.placeholder"))
            for frame in frames.values():
                combo.addItem(frame.name)
            combo.setCurrentIndex(self.frame_indices.get(selected, 0))
            combo.blockSignals(blocked)
        if not keep_selection:
            self.face_index = None
        self._update_pose()

    def set_frame(self, slot, key):
        combo = self.a if slot == "A" else self.b
        index = self.frame_indices.get(key)
        if index is not None:
            combo.setCurrentIndex(index)
            self.pose_dock.show()
            self.pose_dock.raise_()

    def _swap(self):
        first = self.a.currentIndex()
        blocked = self.a.blockSignals(True)
        self.a.setCurrentIndex(self.b.currentIndex())
        self.a.blockSignals(blocked)
        self.b.setCurrentIndex(first)

    def _update_pose(self, *_):
        reference, target = (self.frames.get(key) for key in self.keys())
        self.a.setToolTip(reference.name if reference else "")
        self.b.setToolTip(target.name if target else "")
        self.result = relative_frame_pose(reference, target) if reference and target else None
        self.swap.setEnabled(self.result is not None)
        self.copy.setEnabled(self.result is not None)
        if self.result is None:
            self.pose_text.setText(tr("viewpoints.pose.choose"))
        else:
            translation = self.result[:3, 3]
            angles = fixed_xyz_angles(rotation_to_quaternion(self.result[:3, :3]))
            angles = [round(angle, 3) + 0.0 for angle in angles]
            angles = [180.0 if angle == -180.0 else angle for angle in angles]
            distance_text = "\n".join(f"{axis}  {round(value, 3) + 0.0:.3f} mm"
                                      for axis, value in zip("XYZ", translation))
            rotation_text = "\n".join(f"R{axis}  {value:.3f}°" for axis, value in zip("xyz", angles))
            self.pose_text.setText(f"{distance_text}\n\n{tr('viewpoints.pose.fixed_xyz')}\n{rotation_text}")
        self.refresh_badges()
        self.redraw()

    def _copy_matrix(self):
        if self.result is not None:
            text = "\n".join("\t".join(f"{value:.12g}" for value in row) for row in self.result)
            self.widgets.QApplication.clipboard().setText(text)

    def sync_scores(self, state, groups):
        self.state, self.groups = state, groups
        self._refresh_ranking()

    def select_face(self, face_index, candidate=None):
        if self.face_index != face_index and candidate is None:
            self.ranking.setCurrentItem(None)
        self.face_index = face_index
        self._refresh_ranking(candidate)

    def _refresh_ranking(self, candidate=None):
        if candidate is None and self.ranking.currentItem() is not None:
            row = self.ranking.indexOfTopLevelItem(self.ranking.currentItem())
            if 0 <= row < len(self.scores):
                candidate = self.scores[row].record.candidate_index
        index = self.face_index
        records = self.groups.get(index, [])
        point_sets = self.state.face_viewpoint_samples if self.state is not None else []
        self.samples = point_sets[index] if index is not None and index < len(point_sets) else None
        self.scores = rank_viewpoints(records, self.samples) if records and self.samples else []
        self.show_samples.setEnabled(bool(self.samples))
        if index is None:
            heading = tr("viewpoints.score.choose")
        elif self.scores:
            heading = candidate_face_label(index)
        elif records:
            heading = tr("viewpoints.score.unavailable", face=index + 1)
        else:
            heading = tr("viewpoints.score.no_candidates", face=index + 1)
        self.score_heading.setText(heading)

        chosen = {record.candidate_index for record in self.state.optimal_viewpoint_records
                  if record.face_index == index and record.kind != "manual"} if self.state is not None else set()
        blocked = self.ranking.blockSignals(True)
        self.ranking.clear()
        selected = None
        for score in self.scores:
            key = score.record.candidate_index
            label = candidate_label(key)
            if key in chosen:
                label = tr("viewpoints.score.selected", candidate=label)
            item = self.widgets.QTreeWidgetItem(self.ranking, [label, f"{score.total:.6f}"])
            if key == candidate:
                selected = item
        self.ranking.setCurrentItem(selected or self.ranking.topLevelItem(0))
        self.ranking.blockSignals(blocked)
        self._update_distances(self.ranking.currentItem())
        self.redraw()

    def _update_distances(self, item, *_):
        index = self.ranking.indexOfTopLevelItem(item) if item is not None else -1
        self.details.setRowCount(0)
        if index < 0:
            return
        score = self.scores[index]
        self.details.setRowCount(len(score.distances))
        for row, (distance, error) in enumerate(zip(score.distances, score.deviations)):
            for column, value in enumerate((str(row + 1), f"{distance:.6f}", f"{error:.6f}")):
                self.details.setItem(row, column, self.widgets.QTableWidgetItem(value))

    def redraw(self, *_):
        keys = self.keys() if self.pose_dock.isVisible() else (None, None)
        samples = self.samples if self.score_dock.isVisible() and self.show_samples.isChecked() else ()
        self.draw_overlay(tuple(self.frames.get(key) for key in keys), samples or ())


def candidate_face_label(index):
    return tr("viewpoints.tree.face", index=index + 1)


def viewpoint_frame(label, point, orientation):
    if valid_orientation(orientation):
        return InspectableFrame(label, tuple(point.Coord()), tuple(orientation))
    return None
