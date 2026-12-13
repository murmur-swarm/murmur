"""Visualization utilities for interactive optimization plots.

These helpers create matplotlib callbacks that consume the engine callback
shape and render point trajectories for 2D or 3D layouts.
"""
from __future__ import annotations

import logging
from typing import Callable

import numpy as np

logger = logging.getLogger(__name__)


def make_draw_callback(
    desired_points: np.ndarray,
    trail_length: int = 500,
    width_px: int | None = None,
    height_px: int | None = None,
    dpi: int | None = None,
    pos_x: int | None = None,
    pos_y: int | None = None,
    fps: float | int = 10,
    frame_stride: int = 1,
    xlim: tuple[float, float] = (-10, 10),
    ylim: tuple[float, float] = (-10, 10),
    zlim: tuple[float, float] = (-10, 10),
) -> Callable[[np.ndarray, float], None]:
    """Return a callback that draws current and desired points with trails.

    Parameters
    ----------
    desired_points : numpy.ndarray
        Target point coordinates with shape ``(n, 2)`` or ``(n, 3)``.
    trail_length : int, optional
        Number of historical positions to retain per point when drawing trails.
    width_px : int, optional
        Figure width in pixels. Must be provided together with ``height_px``.
    height_px : int, optional
        Figure height in pixels. Must be provided together with ``width_px``.
    dpi : int, optional
        Dots-per-inch used when applying pixel sizes.
    pos_x : int, optional
        Desired window x-position in pixels.
    pos_y : int, optional
        Desired window y-position in pixels.
    fps : float or int, optional
        Target frames per second used for ``plt.pause``.
    frame_stride : int, optional
        Draw every Nth frame.
    xlim : tuple[float, float], optional
        X-axis limits for the plot.
    ylim : tuple[float, float], optional
        Y-axis limits for the plot.
    zlim : tuple[float, float], optional
        Z-axis limits for 3D plots.

    The returned callback also accepts an optional third
    ``communication_enabled`` boolean mask. Failed points are omitted and their
    trails are cleared until they recover.

    Returns
    -------
    Callable
        Callback that renders the current points, desired points, and trails,
        optionally filtered by a per-point communication mask.

    Raises
    ------
    ValueError
        If ``desired_points`` has an invalid shape, ``fps`` is non-positive,
        ``frame_stride`` is not positive, or pixel sizing/positioning is invalid.
    TypeError
        If ``width_px``, ``height_px``, ``pos_x``, ``pos_y``, or ``dpi`` are not
        integers, or ``fps`` is not numeric.

    Notes
    -----
    The callback clears and redraws the axes each frame and enables matplotlib
    interactive mode. Window sizing/positioning depends on the active backend
    and may be ignored if unsupported.
    """
    try:
        import matplotlib.pyplot as plt  # type: ignore
    except Exception:  # pragma: no cover
        logger.warning("matplotlib not available; visualization disabled")

        def _noop(_points: np.ndarray, _loss: float) -> None:
            return

        return _noop

    if (width_px is None) != (height_px is None):
        raise ValueError("Both width_px and height_px must be provided together or both omitted")

    if (pos_x is None) != (pos_y is None):
        raise ValueError("Both pos_x and pos_y must be provided together or both omitted")

    if width_px is not None:
        if not isinstance(width_px, int) or not isinstance(height_px, int):
            raise TypeError("width_px and height_px must be integers")
        if width_px <= 0 or height_px <= 0:
            raise ValueError("width_px and height_px must be positive")

    if dpi is not None:
        if not isinstance(dpi, int) or dpi <= 0:
            raise ValueError("dpi must be a positive integer")

    if pos_x is not None:
        if not isinstance(pos_x, int) or not isinstance(pos_y, int):
            raise TypeError("pos_x and pos_y must be integers")

    if not isinstance(fps, (int, float)):
        raise TypeError("fps must be an int or float")
    if float(fps) <= 0:
        raise ValueError("fps must be greater than 0")

    if not isinstance(frame_stride, int) or frame_stride <= 0:
        raise ValueError("frame_stride must be a positive integer")

    desired_points = np.asarray(desired_points)
    if desired_points.ndim != 2 or desired_points.shape[1] not in (2, 3):
        raise ValueError("desired_points must have shape (N, 2) or (N, 3)")

    dim = int(desired_points.shape[1])
    trails: list[list[tuple[float, ...]]] = [[] for _ in range(len(desired_points))]

    plt.ion()

    if dim == 3:
        from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
        fig = plt.figure()
        ax = fig.add_subplot(111, projection="3d")
    else:
        fig, ax = plt.subplots()

    if width_px is not None and height_px is not None:
        target_dpi = float(dpi) if dpi is not None else float(fig.dpi)
        fig.set_dpi(target_dpi)
        fig.set_size_inches(width_px / target_dpi, height_px / target_dpi, forward=True)

    def _apply_window_geometry() -> None:
        """Attempt to move/resize the GUI window for common matplotlib backends."""
        manager = getattr(fig.canvas, "manager", None)
        if manager is None:
            return

        window = getattr(manager, "window", None)
        backend = str(type(manager)).lower()

        try:
            if window is not None and hasattr(window, "wm_geometry"):
                geometry = ""
                if width_px is not None and height_px is not None:
                    geometry += f"{width_px}x{height_px}"
                if pos_x is not None and pos_y is not None:
                    geometry += f"+{pos_x}+{pos_y}"
                if geometry:
                    window.wm_geometry(geometry)
                return

            if window is not None and hasattr(window, "setGeometry"):
                current_width = int(width_px) if width_px is not None else int(window.width())
                current_height = int(height_px) if height_px is not None else int(window.height())

                if pos_x is not None and pos_y is not None:
                    window.setGeometry(int(pos_x), int(pos_y), current_width, current_height)
                elif width_px is not None and height_px is not None:
                    window.resize(current_width, current_height)
                return

            if window is not None and hasattr(window, "move"):
                if pos_x is not None and pos_y is not None:
                    window.move(int(pos_x), int(pos_y))
                if width_px is not None and height_px is not None and hasattr(window, "resize"):
                    window.resize(int(width_px), int(height_px))
                return

            frame = getattr(manager, "frame", None)
            if frame is not None:
                if width_px is not None and height_px is not None and hasattr(frame, "SetSize"):
                    frame.SetSize((int(width_px), int(height_px)))
                if pos_x is not None and pos_y is not None and hasattr(frame, "SetPosition"):
                    frame.SetPosition((int(pos_x), int(pos_y)))
                return

            logger.debug("Could not find a supported window object for backend %s", backend)

        except Exception:
            logger.debug("Failed to apply window geometry", exc_info=True)

    try:
        fig.canvas.draw()
        fig.canvas.flush_events()
    except Exception:
        logger.debug("Initial canvas draw/flush failed", exc_info=True)

    _apply_window_geometry()

    geometry_applied_once = False
    iteration = 0

    def callback(
        points: np.ndarray,
        _loss: float,
        communication_enabled: np.ndarray | None = None,
        fps: float = fps,
    ) -> None:
        nonlocal geometry_applied_once, iteration

        points = np.asarray(points, dtype=float)
        if communication_enabled is None:
            visible = np.ones(points.shape[0], dtype=bool)
        else:
            visible = np.asarray(communication_enabled, dtype=bool)
            if visible.shape != (points.shape[0],):
                raise ValueError("communication_enabled must have shape (N,)")
        current_iteration = iteration
        iteration += 1

        if current_iteration % frame_stride != 0:
            return

        if points.ndim != 2 or points.shape[1] != dim:
            raise ValueError(f"points must have shape (N, {dim})")

        ax.clear()

        if dim == 3:
            for i, (x, y, z) in enumerate(points):
                if not visible[i]:
                    trails[i].clear()
                    continue
                trails[i].append((float(x), float(y), float(z)))
                if len(trails[i]) > trail_length:
                    trails[i].pop(0)
        else:
            for i, (x, y) in enumerate(points):
                if not visible[i]:
                    trails[i].clear()
                    continue
                trails[i].append((float(x), float(y)))
                if len(trails[i]) > trail_length:
                    trails[i].pop(0)

        if dim == 3:
            for trail in trails:
                if trail:
                    txs = [p[0] for p in trail]
                    tys = [p[1] for p in trail]
                    tzs = [p[2] for p in trail]
                    ax.plot(txs, tys, tzs, color="blue", alpha=0.5)

            visible_points = points[visible]
            xs = [float(p[0]) for p in visible_points]
            ys = [float(p[1]) for p in visible_points]
            zs = [float(p[2]) for p in visible_points]
            ax.scatter(xs, ys, zs, color="blue")

            # Draw index labels near each current point with a small offset
            for i, (x, y, z) in enumerate(points):
                if not visible[i]:
                    continue
                ax.text(float(x) + 0.1, float(y) + 0.1, float(z) + 0.1, str(i), fontsize=9)

            oxs = [float(p[0]) for p in desired_points]
            oys = [float(p[1]) for p in desired_points]
            ozs = [float(p[2]) for p in desired_points]
            ax.scatter(oxs, oys, ozs, color="red", marker="x")

            ax.set_xlim(*xlim)
            ax.set_ylim(*ylim)
            ax.set_zlim(*zlim)

        else:
            for trail in trails:
                if trail:
                    txs = [p[0] for p in trail]
                    tys = [p[1] for p in trail]
                    ax.plot(txs, tys, color="blue", alpha=0.5)

            visible_points = points[visible]
            xs = [float(p[0]) for p in visible_points]
            ys = [float(p[1]) for p in visible_points]
            ax.scatter(xs, ys, color="blue")

            # Draw index labels near each current point with a small offset
            for i, (x, y) in enumerate(points):
                if not visible[i]:
                    continue
                ax.text(float(x) + 0.1, float(y) + 0.1, str(i), fontsize=9)

            oxs = [float(p[0]) for p in desired_points]
            oys = [float(p[1]) for p in desired_points]
            ax.scatter(oxs, oys, color="red", marker="x")

            ax.set_xlim(*xlim)
            ax.set_ylim(*ylim)

        ax.set_title(f"Iteration {current_iteration}")
        ax.grid(True, which="both", linestyle="--", color="gray", alpha=0.5)

        try:
            fig.canvas.draw()
            fig.canvas.flush_events()
        except Exception:
            logger.debug("Canvas draw/flush failed inside callback", exc_info=True)

        if not geometry_applied_once:
            _apply_window_geometry()
            geometry_applied_once = True

        plt.pause(1.0 / float(fps))

    return callback
