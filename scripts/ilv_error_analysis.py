"""Exact event-level model of one interleaved DS-TWR exchange.

Backs the error analysis of the paper (Section "Measurement Error of the
Interleaved Exchange"): clock-rate offsets and relative motion during one
ranging block.  Every frame is propagated at the speed of light between
moving drones, every timestamp is taken in the local clock of the drone that
records it, and the distance is formed exactly as the firmware does
(node_ranging.c: responder side, asymmetric DS-TWR, Eq. (tof) of the paper).

Two results are checked (tests/test_ilv_error_analysis.py):

1. Clock drift.  With rate offsets e_a (initiator) and e_b (responder) and a
   static pair, the estimate is exactly

       z = d * 2 (1 + e_a)(1 + e_b) / (2 + e_a + e_b),

   for every reply time, hence for every response sub-slot k.

2. Motion.  To first order, the estimate equals the true distance at the
   instant the responder transmits its RESPONSE, t_Q.  The residual is bounded
   by (|a_rel| + |v_rel|^2 / d) * T_slot^2 / 16 (curvature of d(t)).

Timing defaults are the committed production values (node_tdma.h with
DEBUG_MODE = 0): 5 ms active slot, C + 2 = 5 phases of 1 ms, RESPONSE k
(0-based) at Poll RX + (k + 1) ms, FINAL at Poll TX + C ms + 1.667 ms.

Run ``python scripts/ilv_error_analysis.py`` for the numbers quoted in the
paper.  Pure standard library (Decimal, 40 digits) so cancellation in
R_a R_b - D_a D_b cannot hide the effects being measured.
"""

from __future__ import annotations

from dataclasses import dataclass
from decimal import Decimal, getcontext
from typing import Sequence, Tuple

getcontext().prec = 40

SPEED_OF_LIGHT = Decimal("299702547")          # bphero_uwb.h SPEED_OF_LIGHT
PHASE_S = Decimal("1e-3")                      # ILV_SUBSLOT_US = 5000 / (C + 2)
Q_TX_OFFSET_S = Decimal("1e-3")                # ILV_Q_TX_OFFSET_US
FINAL_TX_DELAY_S = Decimal("1.667e-3")         # FINAL_TX_DELAY_US
CAP = 3                                        # ILV_CAP for N = 6

Vector = Tuple[Decimal, Decimal, Decimal]


@dataclass(frozen=True)
class Trajectory:
    """Constant-acceleration motion p(t) = p0 + v t + a t^2 / 2 (SI units)."""

    p0: Vector
    v: Vector = (Decimal(0), Decimal(0), Decimal(0))
    a: Vector = (Decimal(0), Decimal(0), Decimal(0))

    def at(self, t: Decimal) -> Vector:
        half = Decimal("0.5")
        return tuple(  # type: ignore[return-value]
            self.p0[i] + self.v[i] * t + half * self.a[i] * t * t for i in range(3)
        )


def _vec(values: Sequence[float | str | int]) -> Vector:
    return tuple(Decimal(str(x)) for x in values)  # type: ignore[return-value]


def trajectory(p0, v=(0, 0, 0), a=(0, 0, 0)) -> Trajectory:
    return Trajectory(_vec(p0), _vec(v), _vec(a))


def distance(p: Vector, q: Vector) -> Decimal:
    return sum(((p[i] - q[i]) ** 2 for i in range(3)), Decimal(0)).sqrt()


def _arrival(tx_time: Decimal, src: Trajectory, dst: Trajectory) -> Decimal:
    """True arrival time of a frame sent by ``src`` at ``tx_time`` (fixed point)."""
    t = tx_time
    origin = src.at(tx_time)
    for _ in range(50):
        t_next = tx_time + distance(origin, dst.at(t)) / SPEED_OF_LIGHT
        if t_next == t:
            break
        t = t_next
    return t


@dataclass(frozen=True)
class Exchange:
    estimate_m: Decimal       # z_ij formed by the responder
    t_poll: Decimal           # true times of the three frames
    t_response: Decimal
    t_final: Decimal


def simulate_exchange(
    k: int,
    initiator: Trajectory,
    responder: Trajectory,
    *,
    e_a: Decimal = Decimal(0),
    e_b: Decimal = Decimal(0),
    phase_s: Decimal = PHASE_S,
    q_offset_s: Decimal = Q_TX_OFFSET_S,
    final_delay_s: Decimal = FINAL_TX_DELAY_S,
    cap: int = CAP,
) -> Exchange:
    """One POLL / RESPONSE(k) / FINAL exchange, timestamps in local clocks.

    Local clock of the initiator: (1 + e_a) t; of the responder: (1 + e_b) t.
    """
    if not 0 <= k < cap:
        raise ValueError("response index k must be in [0, cap)")
    one = Decimal(1)
    t_p = Decimal(0)
    t_p_rx = _arrival(t_p, initiator, responder)
    # Responder: delayed TX anchored to its Poll RX timestamp (local clock).
    t_q = ((one + e_b) * t_p_rx + k * phase_s + q_offset_s) / (one + e_b)
    t_q_rx = _arrival(t_q, responder, initiator)
    # Initiator: delayed FINAL anchored to its Poll TX timestamp (local clock).
    t_f = ((one + e_a) * t_p + cap * phase_s + final_delay_s) / (one + e_a)
    t_f_rx = _arrival(t_f, initiator, responder)

    r_a = (one + e_a) * (t_q_rx - t_p)
    d_a = (one + e_a) * (t_f - t_q_rx)
    r_b = (one + e_b) * (t_f_rx - t_q)
    d_b = (one + e_b) * (t_q - t_p_rx)
    tof = (r_a * r_b - d_a * d_b) / (r_a + r_b + d_a + d_b)
    return Exchange(SPEED_OF_LIGHT * tof, t_p, t_q, t_f)


def drift_estimate(d: Decimal, e_a: Decimal, e_b: Decimal) -> Decimal:
    """Exact static-pair estimate under clock-rate offsets (independent of k)."""
    one = Decimal(1)
    return d * 2 * (one + e_a) * (one + e_b) / (2 + e_a + e_b)


def motion_bound(a_rel: float, v_rel: float, d: float, t_slot: float) -> float:
    """Upper bound on |z - d(t_Q)| from the curvature of d(t) over one slot."""
    return (abs(a_rel) + v_rel * v_rel / d) * t_slot * t_slot / 16.0


def _report() -> None:
    print("Clock drift, static pair d = 7 m (error identical for every k):")
    for e_a, e_b in (("20e-6", "-15e-6"), ("10e-6", "10e-6"), ("20e-6", "20e-6")):
        ea, eb = Decimal(e_a), Decimal(e_b)
        errors = [
            simulate_exchange(k, trajectory((0, 0, 0)), trajectory((7, 0, 0)),
                              e_a=ea, e_b=eb).estimate_m - 7
            for k in range(CAP)
        ]
        print(f"  e_a={e_a:>7} e_b={e_b:>7}: error = "
              + ", ".join(f"{float(x) * 1e3:.4f} mm" for x in errors))

    print("\nMotion, d0 = 2 m, relative speed ~8.5 m/s, relative accel 35 m/s^2:")
    ini = trajectory((0, 0, 0), (4, 0, 0), (25, 0, 0))
    res = trajectory((2, 0, 0), (-4, 3, 0), (0, -25, 0))
    for k in range(CAP):
        ex = simulate_exchange(k, ini, res, e_a=Decimal("5e-6"), e_b=Decimal("-5e-6"))
        d_at = {name: distance(ini.at(t), res.at(t))
                for name, t in (("poll", ex.t_poll), ("response", ex.t_response),
                                ("final", ex.t_final))}
        print(f"  k={k}: z-d(poll)={float(ex.estimate_m - d_at['poll']) * 100:+.2f} cm"
              f"  z-d(response)={float(ex.estimate_m - d_at['response']) * 1e6:+.1f} um"
              f"  z-d(final)={float(ex.estimate_m - d_at['final']) * 100:+.2f} cm")
    print(f"  bound (|a|+v^2/d) T^2/16 = {motion_bound(35.0, 8.5, 2.0, 5e-3) * 1e6:.0f} um")


if __name__ == "__main__":
    _report()
