"""Shared pytest configuration for simulator tests."""

from __future__ import annotations

import os
from pathlib import Path
import tempfile


def pytest_configure(config) -> None:
    """Use an ASCII-only temporary root owned by the current test process."""
    if config.option.basetemp is not None:
        return
    config.option.basetemp = Path(tempfile.gettempdir()) / f"murmur-pytest-{os.getpid()}"
