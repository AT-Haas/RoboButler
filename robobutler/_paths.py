"""File locations shared by repository entry points."""

from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]


def source_file(module):
    """Locate a RoboButler module's source for experiment provenance."""
    return PROJECT_ROOT.joinpath(*module.split(".")).with_suffix(".py")
