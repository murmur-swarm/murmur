"""C ms_ekf_retune_tilt == Python SwarmEKF.retune_tilt (state and covariance,
exact). The printed predict columns are diagnostics only: the bridge's raw
predict_to already differs from Python without a retune; prediction parity is
checked by golden_replay.py / closed_loop_replay.py."""
import ctypes as C
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
sys.path.insert(0, str(HERE))
import vm_stubs  # noqa: E402
vm_stubs.install()
import golden_replay as gr  # noqa: E402
import simulator.experiments.campaign as campaign  # noqa: E402

D = gr.D


def main() -> int:
    lib = C.CDLL(str(Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "build" / "libmurmur_swarm.so"))
    lib.msb_ekf_new.restype = C.c_void_p
    lib.msb_ekf_clone.restype = C.c_void_p
    lib.msb_ekf_clone.argtypes = [C.c_void_p]
    lib.msb_ekf_set_state.argtypes = [C.c_void_p, D, D, C.c_double, D]
    lib.msb_ekf_get.argtypes = [C.c_void_p, D, D, D]
    lib.msb_ekf_predict.argtypes = [C.c_void_p, C.c_double]
    lib.msb_ekf_retune_tilt.argtypes = [C.c_void_p, C.c_double, C.c_double]
    worst = 0.0
    for structure, seed in (("ring:6", 1), ("layers:6", 2)):
        case = campaign.make_case(structure, seed, 6.0, imu_sharing="report", dither_amplitude_m=0.05)
        _, engine = campaign.build_runner(case) if hasattr(campaign, "build_runner") else (None, None)
        for _ in range(int(6.0 / engine.cfg.runtime.dt)):
            engine.step()
        py = engine.swarm_filters[0].copy()
        n, d = py.n_points, py.spatial_dimension
        status = C.c_int(0)
        h = lib.msb_ekf_new(gr.cfg_array(py.cfg).ctypes.data_as(D), n, d, np.zeros((n, 3)).ctypes.data_as(D), None, C.byref(status))
        acc = np.zeros((n, 3)); acc[:, :d] = py.accelerations
        x = np.ascontiguousarray(py.x); P = np.ascontiguousarray(py.P)
        lib.msb_ekf_set_state(h, x.ctypes.data_as(D), P.ctypes.data_as(D), py.filter_time_s, acc.ctypes.data_as(D))
        std, tau = 9.80665 * np.radians(3.0), 100.0
        base = py.copy()
        h0 = lib.msb_ekf_clone(h) if hasattr(lib, "msb_ekf_clone") else None

        def cget(hh):
            xc = np.zeros(py.x.size); Pc = np.zeros(py.P.size); tc = np.zeros(1)
            lib.msb_ekf_get(hh, xc.ctypes.data_as(D), Pc.ctypes.data_as(D), tc.ctypes.data_as(D))
            return xc, Pc.reshape(py.P.shape)

        def err(pyf, hh):
            xc, Pc = cget(hh)
            return max(gr.rel_err(xc, pyf.x), gr.rel_err(Pc, pyf.P))

        t1 = py.filter_time_s + 0.73
        e_set = err(py, h)
        # prediction without retune
        base.predict_to(t1); lib.msb_ekf_predict(h0, t1); e_pred = err(base, h0)
        # retune only
        py.retune_tilt(std, tau)
        rc = lib.msb_ekf_retune_tilt(h, std, tau)
        assert rc == 0, rc
        e_ret = err(py, h)
        py.predict_to(t1); lib.msb_ekf_predict(h, t1)
        e = err(py, h)
        print(f"{structure}: size {py.x.size}, set {e_set:.1e} predict-only {e_pred:.1e} retune {e_ret:.1e} retune+predict {e:.1e}")
        worst = max(worst, e_ret)   # raw predict_to differs C vs Python already without a retune (golden replay covers prediction)
    print("PASS" if worst < 1e-10 else "FAIL", worst)
    return 0 if worst < 1e-10 else 1


if __name__ == "__main__":
    raise SystemExit(main())
