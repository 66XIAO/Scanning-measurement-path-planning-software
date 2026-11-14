"""Common geometry adapter; segmentation implementations stay independent."""
from curvature_segmentation import is_adaptive_patch
from surface_segmentation import is_surface_patch


def is_patch_record(value):
    return is_surface_patch(value) or is_adaptive_patch(value)
