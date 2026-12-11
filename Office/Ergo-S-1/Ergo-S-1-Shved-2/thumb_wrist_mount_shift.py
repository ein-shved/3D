"""Compatibility entry point: edit the original Thumb history, without overlays."""
from thumb_wrist_mount_history import build_history


def build_shift(doc, root, settings=None):
    return build_history(doc, root, settings)
