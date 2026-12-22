import numpy as np
import pytest
from scipy.optimize import linear_sum_assignment

from tracking import assignment as A


@pytest.mark.parametrize("n,m", [(1, 1), (3, 3), (4, 7), (7, 4), (10, 10), (1, 5), (5, 1), (12, 9)])
def test_own_hungarian_is_optimal(n, m, monkeypatch):
    """La implementación propia (sin scipy) debe dar el mismo coste óptimo que scipy."""
    monkeypatch.setattr(A, "_scipy_lsa", None)
    rng = np.random.default_rng(n * 100 + m)
    for _ in range(25):
        cost = rng.random((n, m))
        pairs = A._solve(cost)
        assert len(pairs) == min(n, m)
        assert len({i for i, _ in pairs}) == len(pairs) and len({j for _, j in pairs}) == len(pairs)
        own = sum(cost[i, j] for i, j in pairs)
        r, c = linear_sum_assignment(cost)
        assert own == pytest.approx(cost[r, c].sum())


def test_threshold_leaves_pairs_unmatched():
    cost = np.array([[0.1, 0.9],
                     [0.95, 0.99]])
    matches, ur, uc = A.linear_assignment(cost, thresh=0.8)
    assert matches == [(0, 0)]
    assert ur == [1] and uc == [1]


def test_valid_pairs_are_maximised_before_cost():
    # Asignar (0,0)=0.0 dejaría la fila 1 sin pareja válida; lo óptimo es (0,1)+(1,0).
    cost = np.array([[0.0, 0.5],
                     [0.6, 1.5]])
    matches, ur, uc = A.linear_assignment(cost, thresh=1.0)
    assert sorted(matches) == [(0, 1), (1, 0)]
    assert not ur and not uc


def test_empty_inputs():
    assert A.linear_assignment(np.zeros((0, 3)), 0.5) == ([], [], [0, 1, 2])
    assert A.linear_assignment(np.zeros((2, 0)), 0.5) == ([], [0, 1], [])


def test_works_without_scipy_end_to_end(monkeypatch):
    monkeypatch.setattr(A, "_scipy_lsa", None)
    cost = np.array([[0.2, 0.9, 0.9], [0.9, 0.1, 0.9]])
    matches, ur, uc = A.linear_assignment(cost, 0.5)
    assert sorted(matches) == [(0, 0), (1, 1)] and uc == [2]
