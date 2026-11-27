"""Colors shared by immediate OCC drawing and full scene redraws."""
from OCC.Display.OCCViewer import rgb_color
from viewport_background import apply_viewport_background, read_viewport_background

MODEL = rgb_color(0.78, 0.81, 0.83)
PATCHES = (
    rgb_color(0.76, 0.82, 0.84), rgb_color(0.81, 0.83, 0.79),
    rgb_color(0.79, 0.81, 0.87), rgb_color(0.84, 0.82, 0.78),
)
SELECTED = rgb_color(0.35, 0.70, 0.78)
CENTER = rgb_color(0.92, 0.63, 0.23)
CANDIDATE = rgb_color(0.21, 0.48, 0.75)
OPTIMAL = rgb_color(0.20, 0.64, 0.42)
PATH = rgb_color(0.56, 0.32, 0.67)
SENSOR = rgb_color(0.13, 0.62, 0.65)
ERROR = rgb_color(0.79, 0.28, 0.26)


def configure_viewer(display, settings=None):
    """Use a neutral viewport when supported by the installed pythonOCC."""
    scheme = str(settings.value("colorScheme", "light")) if settings is not None else "light"
    apply_viewport_background(
        display, read_viewport_background(settings), color_scheme=scheme, redraw=False)
    try:
        from OCC.Core.Quantity import Quantity_Color, Quantity_TOC_RGB
        hover = display.Context.HighlightStyle()
        hover.SetColor(Quantity_Color(0.48, 0.75, 0.81, Quantity_TOC_RGB))
        selected = display.Context.SelectionStyle()
        selected.SetColor(Quantity_Color(0.35, 0.70, 0.78, Quantity_TOC_RGB))
    except (AttributeError, TypeError):
        pass
