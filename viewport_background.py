"""Validated UI preferences, editor widget, and OCC applier for 3D viewport background."""
import re

from i18n import tr


VIEWPORT_BG_PRESETS = (
    "default",
    "follow_theme",
    "pure_white",
    "cad_sky",
    "warm_gray",
    "dark_slate",
    "pure_black",
    "custom_solid",
    "custom_gradient",
)

GRADIENT_DIRECTIONS = ("vertical", "horizontal", "diagonal")

PRESET_DEFINITIONS = {
    "default": {
        "kind": "gradient",
        "top_color": "#EEF2F5",
        "bottom_color": "#CFD8DF",
        "gradient_direction": "vertical",
    },
    "pure_white": {
        "kind": "solid",
        "top_color": "#FFFFFF",
        "bottom_color": "#FFFFFF",
        "gradient_direction": "vertical",
    },
    "cad_sky": {
        "kind": "gradient",
        "top_color": "#C8DDF0",
        "bottom_color": "#F3F7FA",
        "gradient_direction": "vertical",
    },
    "warm_gray": {
        "kind": "gradient",
        "top_color": "#E9E6E1",
        "bottom_color": "#CFCAC2",
        "gradient_direction": "vertical",
    },
    "dark_slate": {
        "kind": "gradient",
        "top_color": "#2A3540",
        "bottom_color": "#182026",
        "gradient_direction": "vertical",
    },
    "pure_black": {
        "kind": "solid",
        "top_color": "#000000",
        "bottom_color": "#000000",
        "gradient_direction": "vertical",
    },
}

THEME_VIEWPORT_MAP = {
    "light": "default",
    "dark": "dark_slate",
    "high_contrast": "pure_black",
}

DEFAULT_VIEWPORT_BACKGROUND = {
    "preset": "default",
    "solid_color": "#FFFFFF",
    "top_color": "#EEF2F5",
    "bottom_color": "#CFD8DF",
    "gradient_direction": "vertical",
}

LIGHT_TRIEDRON_INK = "#F2F6FA"
DARK_TRIEDRON_INK = "#1C252C"


def normalize_hex_color(value, field_name="color"):
    if not isinstance(value, str):
        raise ValueError("{} must be #RRGGBB".format(field_name))
    text = value.strip()
    if re.fullmatch(r"#[0-9a-fA-F]{3}", text):
        text = "#" + "".join(ch * 2 for ch in text[1:])
    if not re.fullmatch(r"#[0-9a-fA-F]{6}", text):
        raise ValueError("{} must be #RRGGBB".format(field_name))
    return text.upper()


def hex_to_rgb_unit(hex_color):
    normalized = normalize_hex_color(hex_color)
    return (
        int(normalized[1:3], 16) / 255.0,
        int(normalized[3:5], 16) / 255.0,
        int(normalized[5:7], 16) / 255.0,
    )


def _srgb_luminance(hex_color):
    channels = hex_to_rgb_unit(hex_color)
    linear = [
        c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
        for c in channels
    ]
    return 0.2126 * linear[0] + 0.7152 * linear[1] + 0.0722 * linear[2]


def _contrast_ratio(lum_a, lum_b):
    low, high = (lum_a, lum_b) if lum_a <= lum_b else (lum_b, lum_a)
    return (high + 0.05) / (low + 0.05)


def choose_triedron_color(top_color, bottom_color, kind="gradient",
                          gradient_direction="vertical"):
    """Pick a dark or light corner-trihedron label color that stays legible."""
    top_lum = _srgb_luminance(top_color)
    bottom_lum = _srgb_luminance(bottom_color)
    if kind == "solid":
        sample_lum = top_lum
    elif gradient_direction == "vertical":
        sample_lum = 0.25 * top_lum + 0.75 * bottom_lum
    else:
        sample_lum = 0.5 * top_lum + 0.5 * bottom_lum

    dark_lum = _srgb_luminance(DARK_TRIEDRON_INK)
    light_lum = _srgb_luminance(LIGHT_TRIEDRON_INK)
    if _contrast_ratio(dark_lum, sample_lum) >= _contrast_ratio(light_lum, sample_lum):
        return DARK_TRIEDRON_INK
    return LIGHT_TRIEDRON_INK


def normalize_viewport_background(values):
    if not isinstance(values, dict):
        raise ValueError("Viewport background style must be an object")
    result = dict(DEFAULT_VIEWPORT_BACKGROUND)
    if "preset" in values and values["preset"] not in ("", None):
        preset = values["preset"]
        if not isinstance(preset, str) or preset not in VIEWPORT_BG_PRESETS:
            raise ValueError("Unsupported viewport background preset")
        result["preset"] = preset
    for key in ("solid_color", "top_color", "bottom_color"):
        if key in values and values[key] not in ("", None):
            result[key] = normalize_hex_color(values[key], key)
    if "gradient_direction" in values and values["gradient_direction"] not in ("", None):
        direction = values["gradient_direction"]
        if not isinstance(direction, str) or direction not in GRADIENT_DIRECTIONS:
            raise ValueError("Unsupported viewport gradient direction")
        result["gradient_direction"] = direction
    return result


def resolve_viewport_background(values=None, color_scheme="light"):
    """Resolve presets and theme links into concrete rendering parameters."""
    config = normalize_viewport_background(values or {})
    preset = config["preset"]
    if preset == "follow_theme":
        mapped = THEME_VIEWPORT_MAP.get(str(color_scheme or "light"), "default")
        spec = PRESET_DEFINITIONS[mapped]
        kind = spec["kind"]
        top_color = spec["top_color"]
        bottom_color = spec["bottom_color"]
        direction = spec["gradient_direction"]
    elif preset in PRESET_DEFINITIONS:
        spec = PRESET_DEFINITIONS[preset]
        kind = spec["kind"]
        top_color = spec["top_color"]
        bottom_color = spec["bottom_color"]
        direction = spec["gradient_direction"]
    elif preset == "custom_solid":
        kind = "solid"
        top_color = config["solid_color"]
        bottom_color = config["solid_color"]
        direction = config["gradient_direction"]
    else:
        kind = "gradient"
        top_color = config["top_color"]
        bottom_color = config["bottom_color"]
        direction = config["gradient_direction"]

    triedron_color = choose_triedron_color(
        top_color, bottom_color, kind=kind, gradient_direction=direction
    )
    return {
        "preset": preset,
        "kind": kind,
        "top_color": top_color,
        "bottom_color": bottom_color,
        "gradient_direction": direction,
        "triedron_color": triedron_color,
    }


def read_viewport_background(settings):
    if settings is None:
        return dict(DEFAULT_VIEWPORT_BACKGROUND)
    values = {}
    for key, default in DEFAULT_VIEWPORT_BACKGROUND.items():
        values[key] = settings.value("viewportBg/" + key, default)
    try:
        return normalize_viewport_background(values)
    except (TypeError, ValueError):
        return dict(DEFAULT_VIEWPORT_BACKGROUND)


def write_viewport_background(settings, values):
    normalized = normalize_viewport_background(values)
    for key, value in normalized.items():
        settings.setValue("viewportBg/" + key, value)
    return normalized


def _occ_color(hex_color):
    r, g, b = hex_to_rgb_unit(hex_color)
    try:
        from OCC.Core import Quantity
        toc = getattr(Quantity, "Quantity_TOC_sRGB", Quantity.Quantity_TOC_RGB)
        return Quantity.Quantity_Color(r, g, b, toc)
    except ImportError:
        return (r, g, b)


def _gradient_fill_method(direction):
    try:
        from OCC.Core import Aspect
        mapping = {
            "none": int(getattr(Aspect, "Aspect_GFM_NONE", 0)),
            "horizontal": int(getattr(Aspect, "Aspect_GFM_HOR", 1)),
            "vertical": int(getattr(Aspect, "Aspect_GFM_VER", 2)),
            "diagonal": int(getattr(Aspect, "Aspect_GFM_DIAG1", 3)),
        }
        return mapping.get(direction, mapping["vertical"])
    except ImportError:
        fallback = {"none": 0, "horizontal": 1, "vertical": 2, "diagonal": 3}
        return fallback.get(direction, 2)


def apply_viewport_background(display, config=None, color_scheme="light", redraw=True):
    """Apply a solid or gradient background to the 3D CAD viewer when present."""
    resolved = resolve_viewport_background(config, color_scheme=color_scheme)
    view = getattr(display, "View", None) if display is not None else None
    if view is None:
        return resolved

    top = _occ_color(resolved["top_color"])
    bottom = _occ_color(resolved["bottom_color"])
    if resolved["kind"] == "solid":
        none_style = _gradient_fill_method("none")
        try:
            view.SetBgGradientStyle(none_style, False)
        except (AttributeError, TypeError):
            try:
                view.SetBgGradientColors(top, top, none_style, False)
            except (AttributeError, TypeError):
                pass
        try:
            view.SetBackgroundColor(top)
        except (AttributeError, TypeError):
            try:
                view.SetBgGradientColors(
                    top, top, _gradient_fill_method("vertical"), False
                )
            except (AttributeError, TypeError):
                pass
    else:
        fill_method = _gradient_fill_method(resolved["gradient_direction"])
        try:
            view.SetBgGradientColors(top, bottom, fill_method, False)
        except (AttributeError, TypeError):
            try:
                view.SetBackgroundColor(top)
            except (AttributeError, TypeError):
                pass

    try:
        from OCC.Core.Aspect import Aspect_TOTP_RIGHT_LOWER
        from OCC.Core.V3d import V3d_ZBUFFER
        triedron_ink = _occ_color(resolved["triedron_color"])
        view.TriedronDisplay(
            Aspect_TOTP_RIGHT_LOWER, triedron_ink, 0.1, V3d_ZBUFFER
        )
    except (ImportError, AttributeError, TypeError):
        pass

    if redraw:
        try:
            view.Redraw()
        except (AttributeError, TypeError):
            try:
                display.Repaint()
            except (AttributeError, TypeError):
                pass
    return resolved


class ViewportBackgroundEditor:
    """Self-contained QGroupBox section for 3D CAD viewport background colors."""

    def __init__(self, QtGui, QtWidgets, dialog, settings, display, scheme_getter):
        self.QtGui = QtGui
        self.QtWidgets = QtWidgets
        self.dialog = dialog
        self.settings = settings
        self.display = display
        self.scheme_getter = scheme_getter
        self.original = read_viewport_background(settings)
        self.state = dict(self.original)

        box = QtWidgets.QGroupBox(tr("ui.color.group.viewport"), dialog)
        box.setObjectName("ViewportColorsGroup")
        form = QtWidgets.QFormLayout(box)

        self.vp_preset = QtWidgets.QComboBox(box)
        self.vp_preset.setObjectName("ViewportBgPreset")
        for value in VIEWPORT_BG_PRESETS:
            self.vp_preset.addItem(tr("ui.viewport_bg.preset." + value), value)
        self.vp_preset.setCurrentIndex(
            max(self.vp_preset.findData(self.state["preset"]), 0))
        form.addRow(tr("ui.viewport_bg.preset"), self.vp_preset)

        self.vp_top_label = QtWidgets.QLabel(tr("ui.viewport_bg.top_color"), box)
        self.vp_top_swatch = self._make_swatch(box)
        self.vp_top = QtWidgets.QLineEdit(box)
        self.vp_top.setObjectName("ViewportBgTopColor")
        self.vp_top.setPlaceholderText("#RRGGBB")
        self.vp_top_choose = QtWidgets.QPushButton("…", box)
        self.vp_top_choose.setObjectName("ViewportBgTopPicker")
        form.addRow(self.vp_top_label, self._make_color_row(
            box, self.vp_top_swatch, self.vp_top, self.vp_top_choose))

        self.vp_bottom_label = QtWidgets.QLabel(tr("ui.viewport_bg.bottom_color"), box)
        self.vp_bottom_swatch = self._make_swatch(box)
        self.vp_bottom = QtWidgets.QLineEdit(box)
        self.vp_bottom.setObjectName("ViewportBgBottomColor")
        self.vp_bottom.setPlaceholderText("#RRGGBB")
        self.vp_bottom_choose = QtWidgets.QPushButton("…", box)
        self.vp_bottom_choose.setObjectName("ViewportBgBottomPicker")
        form.addRow(self.vp_bottom_label, self._make_color_row(
            box, self.vp_bottom_swatch, self.vp_bottom, self.vp_bottom_choose))

        self.vp_direction = QtWidgets.QComboBox(box)
        self.vp_direction.setObjectName("ViewportBgDirection")
        for direction in GRADIENT_DIRECTIONS:
            self.vp_direction.addItem(
                tr("ui.viewport_bg.direction." + direction), direction)
        form.addRow(tr("ui.viewport_bg.gradient_direction"), self.vp_direction)

        self.vp_preset.currentIndexChanged.connect(self._on_preset_changed)
        self.vp_top.editingFinished.connect(self.preview)
        self.vp_bottom.editingFinished.connect(self.preview)
        self.vp_direction.currentIndexChanged.connect(self.preview)
        self.vp_top_choose.clicked.connect(self._pick_top_color)
        self.vp_bottom_choose.clicked.connect(self._pick_bottom_color)

        self.group_box = box
        self.sync_controls()

    def _make_swatch(self, parent):
        chip = self.QtWidgets.QLabel(parent)
        chip.setFixedSize(18, 18)
        return chip

    def _make_color_row(self, parent, swatch, edit, button):
        row = self.QtWidgets.QWidget(parent)
        layout = self.QtWidgets.QHBoxLayout(row)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(swatch)
        layout.addWidget(edit)
        layout.addWidget(button)
        return row

    def _set_swatch(self, swatch, color_text, fallback):
        candidate = self.QtGui.QColor(str(color_text or "").strip())
        hex_value = candidate.name() if candidate.isValid() else fallback
        swatch.setStyleSheet(
            "background: {}; border: 1px solid #7D93A3; border-radius: 3px;".format(
                hex_value))

    def sync_controls(self):
        mode = str(self.vp_preset.currentData() or "default")
        scheme = str(self.scheme_getter() or "light")
        is_solid = mode in ("pure_white", "pure_black", "custom_solid")
        self.vp_top_label.setText(tr(
            "ui.viewport_bg.solid_color" if is_solid else "ui.viewport_bg.top_color"))
        resolved = resolve_viewport_background(
            {**self.state, "preset": mode}, color_scheme=scheme)
        for widget in (self.vp_top, self.vp_bottom, self.vp_direction):
            widget.blockSignals(True)
        try:
            if mode == "custom_solid":
                self.vp_top.setText(self.state["solid_color"])
                self.vp_bottom.setText(self.state["solid_color"])
                self.vp_top.setReadOnly(False)
                self.vp_top.setEnabled(True)
                self.vp_bottom.setReadOnly(True)
                self.vp_bottom.setEnabled(False)
                self.vp_bottom_choose.setEnabled(False)
                self.vp_direction.setEnabled(False)
            elif mode == "custom_gradient":
                self.vp_top.setText(self.state["top_color"])
                self.vp_bottom.setText(self.state["bottom_color"])
                idx = self.vp_direction.findData(self.state["gradient_direction"])
                self.vp_direction.setCurrentIndex(max(idx, 0))
                self.vp_top.setReadOnly(False)
                self.vp_top.setEnabled(True)
                self.vp_bottom.setReadOnly(False)
                self.vp_bottom.setEnabled(True)
                self.vp_bottom_choose.setEnabled(True)
                self.vp_direction.setEnabled(True)
            else:
                self.vp_top.setText(resolved["top_color"])
                self.vp_bottom.setText(resolved["bottom_color"])
                idx = self.vp_direction.findData(resolved["gradient_direction"])
                self.vp_direction.setCurrentIndex(max(idx, 0))
                self.vp_top.setReadOnly(True)
                self.vp_top.setEnabled(True)
                self.vp_bottom.setReadOnly(True)
                self.vp_bottom.setEnabled(resolved["kind"] == "gradient")
                self.vp_bottom_choose.setEnabled(True)
                self.vp_direction.setEnabled(False)
        finally:
            for widget in (self.vp_top, self.vp_bottom, self.vp_direction):
                widget.blockSignals(False)
        self._set_swatch(self.vp_top_swatch, self.vp_top.text(), resolved["top_color"])
        self._set_swatch(
            self.vp_bottom_swatch, self.vp_bottom.text(), resolved["bottom_color"])

    def _on_preset_changed(self):
        self.state["preset"] = str(self.vp_preset.currentData() or "default")
        self.sync_controls()
        self.preview()

    def on_interface_scheme_changed(self):
        if self.vp_preset.currentData() == "follow_theme":
            self.sync_controls()
        self.preview()

    def preview(self):
        scheme = str(self.scheme_getter() or "light")
        mode = str(self.vp_preset.currentData() or "default")
        self.state["preset"] = mode
        if mode == "custom_solid":
            try:
                self.state["solid_color"] = normalize_hex_color(self.vp_top.text())
            except ValueError:
                pass
            self.vp_bottom.setText(self.vp_top.text().strip())
        elif mode == "custom_gradient":
            try:
                self.state["top_color"] = normalize_hex_color(self.vp_top.text())
            except ValueError:
                pass
            try:
                self.state["bottom_color"] = normalize_hex_color(self.vp_bottom.text())
            except ValueError:
                pass
            self.state["gradient_direction"] = str(
                self.vp_direction.currentData() or "vertical")
        resolved = resolve_viewport_background(self.state, color_scheme=scheme)
        self._set_swatch(self.vp_top_swatch, self.vp_top.text(), resolved["top_color"])
        self._set_swatch(
            self.vp_bottom_swatch, self.vp_bottom.text(), resolved["bottom_color"])
        write_viewport_background(self.settings, self.state)
        apply_viewport_background(self.display, self.state, color_scheme=scheme)

    def _pick_top_color(self):
        picked = self.QtWidgets.QColorDialog.getColor(
            self.QtGui.QColor(self.vp_top.text()), self.dialog.parentWidget())
        if not picked.isValid():
            return
        hex_name = picked.name().upper()
        mode = str(self.vp_preset.currentData() or "default")
        if mode not in ("custom_solid", "custom_gradient"):
            resolved_now = resolve_viewport_background(
                self.state, color_scheme=self.scheme_getter())
            if resolved_now["kind"] == "solid":
                self.state["solid_color"] = hex_name
                self.state["preset"] = "custom_solid"
            else:
                self.state["top_color"] = hex_name
                self.state["bottom_color"] = resolved_now["bottom_color"]
                self.state["gradient_direction"] = resolved_now["gradient_direction"]
                self.state["preset"] = "custom_gradient"
            self.vp_preset.blockSignals(True)
            self.vp_preset.setCurrentIndex(
                max(self.vp_preset.findData(self.state["preset"]), 0))
            self.vp_preset.blockSignals(False)
        elif mode == "custom_solid":
            self.state["solid_color"] = hex_name
        else:
            self.state["top_color"] = hex_name
        self.sync_controls()
        self.preview()

    def _pick_bottom_color(self):
        picked = self.QtWidgets.QColorDialog.getColor(
            self.QtGui.QColor(self.vp_bottom.text()), self.dialog.parentWidget())
        if not picked.isValid():
            return
        hex_name = picked.name().upper()
        mode = str(self.vp_preset.currentData() or "default")
        if mode != "custom_gradient":
            resolved_now = resolve_viewport_background(
                self.state, color_scheme=self.scheme_getter())
            self.state["top_color"] = resolved_now["top_color"]
            self.state["bottom_color"] = hex_name
            self.state["gradient_direction"] = resolved_now["gradient_direction"]
            self.state["preset"] = "custom_gradient"
            self.vp_preset.blockSignals(True)
            self.vp_preset.setCurrentIndex(
                max(self.vp_preset.findData("custom_gradient"), 0))
            self.vp_preset.blockSignals(False)
        else:
            self.state["bottom_color"] = hex_name
        self.sync_controls()
        self.preview()

    def attach_buttons(self, buttons, interface_preset, interface_colors, preview_all):
        for std_btn, key in (
                (self.QtWidgets.QDialogButtonBox.Ok, "common.ok"),
                (self.QtWidgets.QDialogButtonBox.Cancel, "common.cancel"),
                (self.QtWidgets.QDialogButtonBox.RestoreDefaults,
                 "ui.color.restore_defaults")):
            widget = buttons.button(std_btn)
            if widget is not None:
                widget.setText(tr(key))

        def restore_defaults():
            interface_preset.blockSignals(True)
            interface_preset.setCurrentIndex(max(interface_preset.findData("light"), 0))
            interface_preset.blockSignals(False)
            for entry in interface_colors.values():
                entry.clear()
            self.state.clear()
            self.state.update(DEFAULT_VIEWPORT_BACKGROUND)
            self.vp_preset.blockSignals(True)
            self.vp_preset.setCurrentIndex(max(self.vp_preset.findData("default"), 0))
            self.vp_preset.blockSignals(False)
            self.sync_controls()
            preview_all()

        restore_btn = buttons.button(self.QtWidgets.QDialogButtonBox.RestoreDefaults)
        if restore_btn is not None:
            restore_btn.clicked.connect(restore_defaults)

    def restore(self):
        write_viewport_background(self.settings, self.original)
        orig_scheme = str(self.settings.value("colorScheme", "") or "light")
        apply_viewport_background(
            self.display, self.original, color_scheme=orig_scheme)

    def validate_or_restore(self, original_interface, reapply_theme):
        mode = str(self.vp_preset.currentData() or "default")
        try:
            if mode == "custom_solid":
                self.state["solid_color"] = normalize_hex_color(self.vp_top.text())
            elif mode == "custom_gradient":
                self.state["top_color"] = normalize_hex_color(self.vp_top.text())
                self.state["bottom_color"] = normalize_hex_color(self.vp_bottom.text())
                self.state["gradient_direction"] = str(
                    self.vp_direction.currentData() or "vertical")
        except ValueError:
            for key, previous in original_interface.items():
                if previous:
                    self.settings.setValue(key, previous)
                else:
                    self.settings.remove(key)
            reapply_theme()
            self.restore()
            raise ValueError(tr("ui.color.invalid"))
