"""Which pairs to range: a rigid subset instead of all N(N-1)/2 pairs.

With all pairs, every initiator's block holds up to ceil(N/2) responders, so
the TDMA cycle grows ~N^2/2 phases. Ranging only a (redundantly) rigid subset
of the pairs -- each drone's nearest neighbours in the target formation --
keeps the shape fully determined while a block needs only a few responders.
The swarm EKF still estimates every pair (the formation law and the collision
avoidance use all of them); only the measurements are fewer.

Rigidity is tested in the horizontal plane (2N - 3 independent constraints):
relative heights come from the barometers, so a range with a known height
difference is a horizontal distance. Infinitesimal rigidity is checked at the
target positions with a small random perturbation (generic configuration).
Redundant rigidity (still rigid after removing any one pair) keeps the shape
determined when a single range is lost in a cycle.
"""

from __future__ import annotations

import numpy as np

PairKey = tuple[int, int]


def horizontal_positions(distances: np.ndarray, heights: np.ndarray | None = None) -> np.ndarray:
    """Planar positions (classical MDS) from target distances and relative heights."""
    d = np.asarray(distances, dtype=float)
    n = d.shape[0]
    sq = d * d
    if heights is not None:
        h = np.asarray(heights, dtype=float)
        sq = np.maximum(sq - h * h, 0.0)
    j = np.eye(n) - np.ones((n, n)) / n
    b = -0.5 * j @ sq @ j
    values, vectors = np.linalg.eigh(b)
    order = np.argsort(values)[::-1][:2]
    return vectors[:, order] * np.sqrt(np.maximum(values[order], 0.0))


def rigidity_matrix(positions: np.ndarray, pairs: list[PairKey]) -> np.ndarray:
    p = np.asarray(positions, dtype=float)
    n, dim = p.shape
    r = np.zeros((len(pairs), n * dim))
    for row, (a, b) in enumerate(pairs):
        diff = p[a] - p[b]
        r[row, a * dim:(a + 1) * dim] = diff
        r[row, b * dim:(b + 1) * dim] = -diff
    return r


def is_rigid(positions: np.ndarray, pairs: list[PairKey]) -> bool:
    """Infinitesimal rigidity in the plane (rank 2N - 3)."""
    n = np.asarray(positions).shape[0]
    if n <= 1:
        return True
    need = 2 * n - 3 if n >= 2 else 0
    if len(pairs) < need:
        return False
    return int(np.linalg.matrix_rank(rigidity_matrix(positions, pairs), tol=1e-9)) >= need


def is_redundantly_rigid(positions: np.ndarray, pairs: list[PairKey]) -> bool:
    if not is_rigid(positions, pairs):
        return False
    return all(is_rigid(positions, pairs[:k] + pairs[k + 1:]) for k in range(len(pairs)))


def nearest_neighbour_pairs(distances: np.ndarray, k: int) -> list[PairKey]:
    """Union over drones of the pairs to their k nearest neighbours."""
    d = np.asarray(distances, dtype=float)
    n = d.shape[0]
    pairs: set[PairKey] = set()
    for a in range(n):
        order = [b for b in np.argsort(d[a], kind="stable") if b != a][:k]
        for b in order:
            pairs.add((min(a, int(b)), max(a, int(b))))
    return sorted(pairs)


def rigid_ranging_pairs(
    distances: np.ndarray,
    heights: np.ndarray | None = None,
    *,
    min_neighbours: int = 2,
    redundant: bool = True,
    seed: int = 0,
) -> list[PairKey]:
    """Smallest k-nearest-neighbour pair set (k >= min_neighbours) that is rigid.

    Falls back to all pairs when no k < N - 1 gives a (redundantly) rigid set.
    """
    d = np.asarray(distances, dtype=float)
    n = d.shape[0]
    all_pairs = [(a, b) for a in range(n) for b in range(a + 1, n)]
    if n <= 3:
        return all_pairs
    positions = horizontal_positions(d, heights)
    scale = float(np.max(d)) if np.max(d) > 0 else 1.0
    positions = positions + np.random.default_rng(seed).normal(0.0, 1e-3 * scale, positions.shape)
    check = is_redundantly_rigid if redundant else is_rigid
    for k in range(max(1, int(min_neighbours)), n - 1):
        pairs = nearest_neighbour_pairs(d, k)
        if check(positions, pairs):
            return pairs
    return all_pairs


def subset_schedule(node_count: int, pairs: list[PairKey]) -> list[tuple[int, list[int]]]:
    """Blocks for a pair subset, 1-based like ``balanced_schedule``.

    Each pair gets one initiator (never the sink N, which only responds),
    chosen greedily to balance the number of responders per block, since the
    block length is set by the largest one.
    """
    n = int(node_count)
    load = {i: 0 for i in range(1, n)}
    responders: dict[int, list[int]] = {i: [] for i in range(1, n)}
    # Pairs with the sink first (no choice), then the rest by increasing index.
    ordered = sorted(((a + 1, b + 1) for a, b in pairs), key=lambda p: (p[1] != n, p))
    owner: dict[tuple[int, int], int] = {}
    for a, b in ordered:
        candidates = [x for x in (a, b) if x != n]
        initiator = min(candidates, key=lambda x: (load[x], x))
        owner[(a, b)] = initiator
        load[initiator] += 1
    # Local search: move a pair to its other endpoint while that lowers the
    # load of a busiest block (augmenting along chains of length one).
    improved = True
    while improved:
        improved = False
        peak = max(load.values())
        for (a, b), x in sorted(owner.items()):
            if load[x] != peak:
                continue
            y = b if x == a else a
            if y != n and load[y] + 1 < peak:
                owner[(a, b)] = y
                load[x] -= 1
                load[y] += 1
                improved = True
                break
    for (a, b), x in owner.items():
        responders[x].append(b if x == a else a)
    return [(i, sorted(responders[i])) for i in range(1, n)]
