"""Three standard camera shortcuts anchored in the CAD canvas."""

from i18n import tr


FACE_POINTS = {
    "top": ((3, 22), (41, 3), (79, 22), (41, 43)),
    "front": ((3, 22), (41, 43), (41, 80), (3, 59)),
    "right": ((41, 43), (79, 22), (79, 59), (41, 80)),
}
FACE_CENTERS = {"top": (41, 22), "front": (22, 51), "right": (60, 51)}


def create_view_cube(core, gui, widgets, canvas, actions, camera_direction):
    """Use Qt hit targets so cube clicks never reach OCC's model selector."""
    class Face(widgets.QAbstractButton):
        def __init__(self, parent, command):
            super().__init__(parent)
            self.command = command
            polygon = gui.QPolygon([core.QPoint(*point) for point in FACE_POINTS[command]])
            self.setGeometry(polygon.boundingRect())
            offset = self.geometry().topLeft()
            self.shape = polygon.translated(-offset)
            self.text_center = core.QPoint(*FACE_CENTERS[command]) - offset
            self.setMask(gui.QRegion(self.shape))
            self.setObjectName("ViewCube" + command.capitalize())
            self.setCursor(core.Qt.PointingHandCursor)
            self.setFocusPolicy(core.Qt.StrongFocus)
            self.setCheckable(True)
            self.clicked.connect(lambda: actions[command].trigger())

        def nextCheckState(self):
            # Checked state reflects the camera direction, including repeat clicks.
            pass

        def paintEvent(self, _event):
            painter = gui.QPainter(self)
            painter.setRenderHint(gui.QPainter.Antialiasing)
            colors = self.palette()
            emphasized = self.isChecked() or self.underMouse() or self.isDown()
            face = {"top": gui.QPalette.Base, "front": gui.QPalette.Window,
                    "right": gui.QPalette.Light}[self.command]
            painter.setBrush(colors.color(gui.QPalette.Highlight if emphasized else face))
            outline = colors.color(gui.QPalette.Link if emphasized or self.hasFocus() else gui.QPalette.Mid)
            painter.setPen(gui.QPen(outline, 1.8))
            painter.drawPolygon(self.shape)
            role = gui.QPalette.HighlightedText if emphasized else gui.QPalette.WindowText
            painter.setPen(colors.color(role))
            label = core.QRect(self.text_center - core.QPoint(19, 10), core.QSize(38, 20))
            painter.drawText(label, core.Qt.AlignCenter, self.text())

        def enterEvent(self, event):
            self.update()
            super().enterEvent(event)

        def leaveEvent(self, event):
            self.update()
            super().leaveEvent(event)

    class ViewCube(widgets.QWidget):
        def __init__(self):
            super().__init__(canvas)
            self.setObjectName("ViewportViewCube")
            self.setAttribute(core.Qt.WA_NativeWindow)
            self.setFixedSize(83, 84)
            self.faces = {command: Face(self, command) for command in ("top", "front", "right")}
            region = gui.QRegion()
            for face in self.faces.values():
                region = region.united(face.mask().translated(face.pos()))
            self.setMask(region)
            canvas.installEventFilter(self)
            self.retranslate()
            self.reposition()
            self.sync_orientation()

        def eventFilter(self, watched, event):
            if watched is canvas:
                if event.type() in (core.QEvent.Resize, core.QEvent.Show):
                    self.reposition()
                elif event.type() == core.QEvent.MouseButtonRelease:
                    core.QTimer.singleShot(0, self.sync_orientation)
            return super().eventFilter(watched, event)

        def reposition(self):
            margin = 12
            x = canvas.width() - self.width() - margin
            y = canvas.height() - self.height() - margin
            self.setVisible(x >= margin and y >= margin)
            if x >= margin and y >= margin:
                self.move(x, y)
                self.raise_()

        def sync_orientation(self):
            direction = camera_direction()
            projections = {"front": direction.Y(), "right": -direction.X(), "top": -direction.Z()}
            for command, face in self.faces.items():
                face.setChecked(projections[command] >= 0.99999)

        def retranslate(self):
            for command, face in self.faces.items():
                face.setText(tr("scene.view_cube." + command))
                face.setToolTip(actions[command].text())
                face.setAccessibleName(actions[command].text())

    return ViewCube()
