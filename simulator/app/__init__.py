"""Application orchestration, command-line, and web interfaces."""

from __future__ import annotations

from typing import Any

__all__ = ["app", "create_app"]


def __dir__() -> list[str]:
    """Return module attributes, including lazy public exports."""
    return sorted(set(globals()) | set(__all__))


def __getattr__(name: str) -> Any:
    """Load the optional FastAPI web application only when requested."""
    if name not in __all__:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

    from .main import app, create_app

    exports = {"app": app, "create_app": create_app}
    globals().update(exports)
    return exports[name]
