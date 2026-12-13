"""Stubs for optional packages missing on the numpy-only VM.

The swarm-EKF code paths never use filterpy or threadpoolctl; the simulator
only constructs (never updates) per-pair filters in swarm mode. Any real use
of the filterpy stub raises, so a run that silently relied on it cannot pass.
"""
from __future__ import annotations

import contextlib
import sys
import types

import numpy as np


def install() -> list[str]:
    stubbed = []
    try:
        import filterpy  # noqa: F401
    except ImportError:
        fp = types.ModuleType("filterpy")
        fk = types.ModuleType("filterpy.kalman")

        class ExtendedKalmanFilter:  # construction only
            def __init__(self, dim_x: int, dim_z: int, dim_u: int = 0) -> None:
                self.dim_x, self.dim_z = dim_x, dim_z
                self.x = np.zeros((dim_x, 1))
                self.P = np.eye(dim_x)
                self.F = np.eye(dim_x)
                self.Q = np.eye(dim_x)
                self.R = np.eye(dim_z)
                self.B = 0

            def __getattr__(self, name):
                raise RuntimeError(f"filterpy stub: ExtendedKalmanFilter.{name} is not available")

        fk.ExtendedKalmanFilter = ExtendedKalmanFilter
        fp.kalman = fk
        sys.modules["filterpy"] = fp
        sys.modules["filterpy.kalman"] = fk
        stubbed.append("filterpy")
    try:
        import threadpoolctl  # noqa: F401
    except ImportError:
        tp = types.ModuleType("threadpoolctl")

        class ThreadpoolController:
            def limit(self, *a, **k):
                return contextlib.nullcontext()

        tp.ThreadpoolController = ThreadpoolController
        tp.threadpool_limits = lambda *a, **k: contextlib.nullcontext()
        sys.modules["threadpoolctl"] = tp
        stubbed.append("threadpoolctl")
    try:
        import scipy  # noqa: F401
    except ImportError:
        sp = types.ModuleType("scipy")
        sl = types.ModuleType("scipy.linalg")

        def expm(a):
            """Matrix exponential (scaling and squaring, Taylor); numpy only."""
            a = np.asarray(a, dtype=float)
            norm = float(np.linalg.norm(a, 1)) if a.size else 0.0
            s = max(0, int(np.ceil(np.log2(norm))) + 1) if norm > 0.5 else 0
            b = a / (2.0 ** s)
            out = np.eye(a.shape[0])
            term = np.eye(a.shape[0])
            for k in range(1, 30):
                term = term @ b / k
                out = out + term
            for _ in range(s):
                out = out @ out
            return out

        sl.expm = expm
        sl.cholesky = np.linalg.cholesky
        sl.solve = np.linalg.solve
        sp.linalg = sl
        sys.modules["scipy"] = sp
        sys.modules["scipy.linalg"] = sl
        stubbed.append("scipy")
    return stubbed
