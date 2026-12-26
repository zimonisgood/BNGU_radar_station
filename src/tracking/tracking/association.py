"""One-to-one matching on a gated track-by-detection cost matrix."""

import numpy as np
from scipy.optimize import linear_sum_assignment


def assign(costs, method, unmatched_cost):
    """Return (track row, detection column) pairs, omitting invalid edges."""
    costs = np.asarray(costs, dtype=float)
    if costs.ndim != 2 or not np.isfinite(unmatched_cost) or unmatched_cost <= 0:
        raise ValueError("Expected a rectangular cost matrix and positive unmatched cost")
    rows, cols = costs.shape
    if rows == 0 or cols == 0:
        return []
    valid = np.isfinite(costs) & (costs >= 0) & (costs < unmatched_cost)
    if method == "hungarian":
        # Each track has an exclusive dummy column, so forbidden edges are never required.
        augmented = np.full((rows, cols + rows), np.inf)
        augmented[:, :cols] = np.where(valid, costs, np.inf)
        augmented[np.arange(rows), cols + np.arange(rows)] = unmatched_cost
        left, right = linear_sum_assignment(augmented)
        return [(int(i), int(j)) for i, j in zip(left, right) if j < cols]
    if method != "greedy":
        raise ValueError(f"Unknown association method {method!r}")
    taken_rows, taken_cols = set(), set()
    pairs = []
    for _, row, col in sorted((costs[i, j], i, j) for i, j in zip(*np.nonzero(valid))):
        if row not in taken_rows and col not in taken_cols:
            pairs.append((int(row), int(col)))
            taken_rows.add(row)
            taken_cols.add(col)
    return pairs
