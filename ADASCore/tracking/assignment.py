"""
Asignación óptima (algoritmo húngaro) con umbral de coste.

Usa `scipy.optimize.linear_sum_assignment` si scipy está instalado. La imagen `adas:pi5`
solo trae numpy (sin scipy ni lap), así que hay una implementación propia, O(n^2 m), más que
suficiente para las <= 30 detecciones por frame (MAX_DETECTIONS) de AsyncADASDetector.
"""

from __future__ import annotations

import os
from typing import List, Tuple

import numpy as np

try:                                              # pragma: no cover - depende del entorno
    if os.environ.get("ADAS_TRACK_NO_SCIPY"):
        raise ImportError
    from scipy.optimize import linear_sum_assignment as _scipy_lsa
except ImportError:                               # pragma: no cover
    _scipy_lsa = None

_FORBIDDEN = 1e6

Matches = List[Tuple[int, int]]


def _hungarian(cost: np.ndarray) -> np.ndarray:
    """Para cada fila de `cost` (n x m, n <= m) devuelve la columna asignada (mínimo coste total)."""
    n, m = cost.shape
    c = cost.tolist()
    INF = float("inf")
    u = [0.0] * (n + 1)
    v = [0.0] * (m + 1)
    p = [0] * (m + 1)           # p[j] = fila asignada a la columna j (1-indexado, 0 = libre)
    way = [0] * (m + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [INF] * (m + 1)
        used = [False] * (m + 1)
        while True:
            used[j0] = True
            i0, delta, j1 = p[j0], INF, 0
            row = c[i0 - 1]
            for j in range(1, m + 1):
                if used[j]:
                    continue
                cur = row[j - 1] - u[i0] - v[j]
                if cur < minv[j]:
                    minv[j], way[j] = cur, j0
                if minv[j] < delta:
                    delta, j1 = minv[j], j
            for j in range(m + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    assign = np.full(n, -1, dtype=int)
    for j in range(1, m + 1):
        if p[j] != 0:
            assign[p[j] - 1] = j - 1
    return assign


def _solve(cost: np.ndarray) -> Matches:
    n, m = cost.shape
    if _scipy_lsa is not None:
        rows, cols = _scipy_lsa(cost)
        return list(zip(rows.tolist(), cols.tolist()))
    if n <= m:
        assign = _hungarian(cost)
        return [(i, int(j)) for i, j in enumerate(assign) if j >= 0]
    assign = _hungarian(cost.T)                  # más filas que columnas: se resuelve transpuesta
    return [(int(i), j) for j, i in enumerate(assign) if i >= 0]


def linear_assignment(cost: np.ndarray, thresh: float) -> Tuple[Matches, List[int], List[int]]:
    """
    Empareja filas con columnas minimizando el coste total, descartando pares con coste > thresh.

    Los pares prohibidos reciben un coste enorme, de modo que primero se maximiza el número de
    pares válidos y después se minimiza su coste.

    Returns: (matches, filas_sin_emparejar, columnas_sin_emparejar)
    """
    cost = np.asarray(cost, dtype=np.float64)
    if cost.size == 0:
        return [], list(range(cost.shape[0])), list(range(cost.shape[1] if cost.ndim == 2 else 0))

    masked = np.where(cost > thresh, _FORBIDDEN, cost)
    matches: Matches = []
    used_r, used_c = set(), set()
    for i, j in _solve(masked):
        if cost[i, j] <= thresh:
            matches.append((int(i), int(j)))
            used_r.add(int(i))
            used_c.add(int(j))
    unmatched_r = [i for i in range(cost.shape[0]) if i not in used_r]
    unmatched_c = [j for j in range(cost.shape[1]) if j not in used_c]
    return matches, unmatched_r, unmatched_c
