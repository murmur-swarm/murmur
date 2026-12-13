"""WP2 step 3, item 4: where does the pyramid's late NEES (~120) come from?

Re-runs one ladder case (default: pyramid_3d, rung 2, imu_dither_oc) and
splits copy 0's position/velocity NEES every second into parts:

* rot_z   -- along the common rotation about the vertical axis (the OC direction),
* rot_xy  -- along common rotations about the two horizontal axes (formation tilt),
* rest    -- everything else (shape, vertical offsets, velocities),

each as (projection of the error)^2 / (projected variance), plus the marginal
NEES/dof of horizontal / vertical positions and velocities, the bias error
(horizontal / vertical) and the top NEES contributors among the eigenvectors
of P (their share of the total and how vertical they are).

    python -m simulator.experiments.pyramid_nees_trace [--seed 2] [--rung 2] [--variant imu_dither_oc] [--out <file>]
"""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np

from simulator.experiments.ekf_ladder_diagnostic import (
    Case,
    _bias_error,
    _rotation_and_shape,
    build_runner,
    rotate_z,
    z_rotation_fit,
)


def rotation_generators(ekf, x: np.ndarray) -> list[np.ndarray]:
    """Position/velocity tangents of common rotations about z, x, y (3-D)."""
    m, d, h = ekf._m, ekf.spatial_dimension, ekf._half
    p = x[:h].reshape(m, d)
    v = x[h : 2 * h].reshape(m, d)
    out = []
    for axis in (np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])):
        out.append(np.concatenate([np.cross(axis, p).ravel(), np.cross(axis, v).ravel()]))
    return out


def directional_nees(e: np.ndarray, P: np.ndarray, g: np.ndarray) -> float:
    """(g^T e)^2 / (g^T P g)."""
    return float((g @ e) ** 2 / (g @ P @ g))


def trace(case: Case) -> list[dict]:
    runner, engine = build_runner(case)
    dt = float(engine.cfg.runtime.dt)
    rows = []
    for k in range(int(engine.cfg.runtime.max_iterations)):
        engine.step()
        if k == 0 or k % int(round(1.0 / dt)) != 0:
            continue
        src = engine._step_source_points
        true_p = np.asarray([p.position for p in src], float)
        true_v = np.asarray([p.velocity for p in src], float)
        ekf = engine.swarm_filters[0]
        h, m2, d = ekf._half, 2 * ekf._half, ekf.spatial_dimension
        truth = ekf.true_state_vector(true_p, true_v)
        e = ekf.x[:m2] - truth
        P = ekf.P[:m2, :m2]
        total = float(e @ np.linalg.solve(P, e))
        gens = rotation_generators(ekf, truth)
        # Split: rotations (z, x, y) jointly, then the remaining subspace.
        G = np.stack(gens, axis=1)
        q, _ = np.linalg.qr(G)
        proj = np.eye(m2) - q @ q.T
        rest = float((proj @ e) @ np.linalg.pinv(proj @ P @ proj, rcond=1e-10) @ (proj @ e))
        horiz = np.tile(np.arange(d) < 2, ekf._m)

        def block(sel_pos: bool, sel_h: bool) -> float:
            idx = np.flatnonzero(np.concatenate([horiz if sel_h else ~horiz] * 2))
            idx = idx[idx < h] if sel_pos else idx[idx >= h]
            eb = e[idx]
            return float(eb @ np.linalg.solve(P[np.ix_(idx, idx)], eb)) / idx.size

        lam, vec = np.linalg.eigh(P)
        contrib = (vec.T @ e) ** 2 / lam
        top = np.argsort(contrib)[::-1][:3]
        vert_mask = np.concatenate([~horiz, ~horiz])
        bias_h2, _, bias_nees = _bias_error(engine, ekf, d)
        est_rel = ekf.x[:h].reshape(ekf._m, d)
        true_rel = (true_p[1:] - true_p[0])[:, :d]
        angle, shape = _rotation_and_shape(est_rel, true_rel)
        # Curvature check: rotate the estimate (positions and velocities) by the
        # exact best-fit z-rotation theta, so the remaining error has no
        # rotation, then add back only the LINEAR rotation part -theta n(x).
        theta = z_rotation_fit(est_rel[:, :2], true_rel[:, :2])
        aligned = np.concatenate(
            [rotate_z(ekf.x[:h], theta, ekf._m, d), rotate_z(ekf.x[h:m2], theta, ekf._m, d)]
        )
        e_inv = aligned - truth
        e_lin = e_inv - theta * gens[0]
        # Same in the ESTIMATE's frame, where P's loose direction n(x_hat)
        # lives: rotate the truth by -theta onto the estimate, then add the
        # linear rotation along the filter's own generator, -theta n(x_hat).
        truth_in_est = np.concatenate(
            [rotate_z(truth[:h], -theta, ekf._m, d), rotate_z(truth[h:], -theta, ekf._m, d)]
        )
        n_hat = ekf.rotation_generator()[:m2]
        e_frame = ekf.x[:m2] - truth_in_est
        e_lin_est = e_frame - theta * n_hat
        sigma_rot = np.radians(ekf.rotation_std_deg())
        rows.append(
            dict(
                t=round(k * dt, 2),
                nees_per_dof=total / m2,
                nees_linear_rotation_per_dof=float(e_lin @ np.linalg.solve(P, e_lin)) / m2,
                nees_rotation_removed_per_dof=float(e_inv @ np.linalg.solve(P, e_inv)) / m2,
                # Linear NEES without the curvature of the finite rotation:
                nees_curvature_free_per_dof=float(e_lin_est @ np.linalg.solve(P, e_lin_est)) / m2,
                nees_frame_rotation_removed_per_dof=float(e_frame @ np.linalg.solve(P, e_frame)) / m2,
                rotation_sigmas=float(abs(theta) / sigma_rot),
                curvature_m=float(np.sqrt(np.mean((1.0 - np.cos(theta)) ** 2 * np.sum(truth[:h].reshape(ekf._m, d)[:, :2] ** 2, axis=1)))),
                rotation_z_deg=float(np.degrees(theta)),
                conditional_rot_z_std_deg=float(np.degrees(1.0 / np.sqrt(gens[0] @ np.linalg.solve(P, gens[0])))),
                rot_z=directional_nees(e, P, gens[0]),
                rot_x=directional_nees(e, P, gens[1]),
                rot_y=directional_nees(e, P, gens[2]),
                rest_per_dof=rest / (m2 - 3),
                pos_h=block(True, True),
                pos_v=block(True, False),
                vel_h=block(False, True),
                vel_v=block(False, False),
                rotation_err_deg=angle,
                shape_residual_m=shape,
                filter_rot_z_std_deg=ekf.rotation_std_deg(),
                bias_err_h_rms=float(np.sqrt(bias_h2)),
                bias_nees_per_dof=bias_nees,
                top_share=[float(contrib[i] / total) for i in top],
                top_vertical_fraction=[float(np.sum(vec[vert_mask, i] ** 2)) for i in top],
                top_velocity_fraction=[float(np.sum(vec[h:, i] ** 2)) for i in top],
                top_rotz_alignment=[
                    float(abs(vec[:, i] @ gens[0]) / np.linalg.norm(gens[0])) for i in top
                ],
                top_eigenvalue=[float(lam[i]) for i in top],
            )
        )
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--structure", default="pyramid_3d")
    parser.add_argument("--seed", type=int, default=2)
    parser.add_argument("--rung", type=int, default=2)
    parser.add_argument("--variant", default="imu_dither_oc")
    parser.add_argument("--rotation-cap", type=float, default=0.0)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    case = replace(
        Case(args.structure, args.rung, "swarm", seed=args.seed, variant=args.variant),
        rotation_cap_deg=args.rotation_cap,
    )
    rows = trace(case)
    keys = ["t", "nees_per_dof", "nees_curvature_free_per_dof", "nees_frame_rotation_removed_per_dof",
            "rotation_z_deg", "filter_rot_z_std_deg", "rotation_sigmas", "curvature_m",
            "pos_h", "vel_h", "shape_residual_m", "bias_err_h_rms", "bias_nees_per_dof"]
    print(" ".join(f"{k:>10s}" for k in keys) + "  top3 share / vert / vel / rotz-align")
    for r in rows:
        if r["t"] % 5 == 0:
            print(
                " ".join(f"{r[k]:10.3g}" for k in keys)
                + "  "
                + " ".join(
                    f"[{s:.2f}/{v:.2f}/{w:.2f}/{a:.2f}]"
                    for s, v, w, a in zip(
                        r["top_share"], r["top_vertical_fraction"], r["top_velocity_fraction"], r["top_rotz_alignment"]
                    )
                )
            )
    if args.out is not None:
        args.out.write_text(json.dumps(rows, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
