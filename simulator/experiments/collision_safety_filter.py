import numpy as np


def safety_projection_accel(
    p,
    v,
    a_i_des,
    d_safe,
    T_b,
    a_j_des=None,
    eps=1e-9,
):
    """
    Safety filter for the acceleration of robot i.

    Definitions:
        p = p_j - p_i
        v = v_j - v_i

    Relative acceleration:
        a_rel = a_j - a_i

    Barrier constraint:
        p^T a_rel >= c

    Therefore:
        p^T (a_j - a_i) >= c
        p^T a_i <= p^T a_j - c

    So we project a_i_des onto:
        p^T a_i <= C

    where:
        C = p^T a_j_des - c

    If a_j_des is unknown, use a_j_des = [0, 0].
    """

    p = np.asarray(p, dtype=float)
    v = np.asarray(v, dtype=float)
    a_i_des = np.asarray(a_i_des, dtype=float)

    if a_j_des is None:
        a_j_des = np.zeros_like(a_i_des)
    else:
        a_j_des = np.asarray(a_j_des, dtype=float)

    p_norm_sq = np.dot(p, p)

    if p_norm_sq < eps:
        return a_i_des.copy(), {
            "modified": False,
            "reason": "p is too small for reliable projection",
            "h": None,
            "hdot": None,
            "c": None,
            "C": None,
        }

    if T_b <= 0:
        raise ValueError("T_b must be positive")

    lambda_b = 1.0 / T_b
    k1 = 2.0 * lambda_b
    k0 = lambda_b * lambda_b

    h = np.dot(p, p) - d_safe * d_safe
    hdot = 2.0 * np.dot(p, v)

    b = 2.0 * np.dot(v, v) + k1 * hdot + k0 * h
    c = -0.5 * b

    C = np.dot(p, a_j_des) - c

    value = np.dot(p, a_i_des)

    if value <= C:
        return a_i_des.copy(), {
            "modified": False,
            "reason": "already safe",
            "h": h,
            "hdot": hdot,
            "c": c,
            "C": C,
            "constraint_value": value,
            "k0": k0,
            "k1": k1,
        }

    correction = ((value - C) / p_norm_sq) * p
    a_i_safe = a_i_des - correction

    return a_i_safe, {
        "modified": True,
        "reason": "projected robot acceleration onto safety half-space",
        "h": h,
        "hdot": hdot,
        "c": c,
        "C": C,
        "constraint_value_before": value,
        "constraint_value_after": np.dot(p, a_i_safe),
        "k0": k0,
        "k1": k1,
    }