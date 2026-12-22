import math

import pytest

from tracking import motion as M
from tracking.geometry import (blind_sector_deg, camera_to_ego, corridor_half_extents, ego_polar,
                               heading_deg, hfov_deg, point_box_distance, time_to_box)

HW, HL = 0.225, 0.325          # 0.25 x 0.45 m inflado 0.10 m


# ------------------------------------------------------------------ geometría
@pytest.mark.parametrize("yaw,expected", [(0, (0.3, 2.0)), (90, (-2.0, 0.3)),
                                          (180, (-0.3, -2.0)), (-90, (2.0, -0.3))])
def test_camera_to_ego_matches_project_convention(yaw, expected):
    x, y = camera_to_ego(0.3, 2.0, yaw)
    assert (x, y) == pytest.approx(expected, abs=1e-9)


def test_heading_convention():
    assert heading_deg(0, 1) == pytest.approx(0)        # hacia el frente
    assert heading_deg(-1, 0) == pytest.approx(90)      # hacia la izquierda
    assert heading_deg(0, -1) == pytest.approx(180)     # hacia atrás
    assert heading_deg(1, 0) == pytest.approx(-90)      # hacia la derecha
    assert heading_deg(0, 0) == 0


def test_ego_polar():
    r, bearing = ego_polar(0, 2)
    assert r == pytest.approx(2) and bearing == pytest.approx(0)
    assert ego_polar(-1, 0)[1] == pytest.approx(90)     # izquierda = +90, como CAMERA_YAWS_DEG


def test_fov_and_blind_sector_of_the_project_cameras():
    fov = hfov_deg(700.0, 640)
    assert fov == pytest.approx(49.1, abs=0.1)
    yaws = {1: 0.0, 2: 180.0, 3: 90.0, 4: -90.0}
    assert blind_sector_deg(yaws, fov) == pytest.approx(360 - 4 * fov, abs=0.01)
    assert blind_sector_deg({1: 0.0, 2: 30.0}, fov) == pytest.approx(360 - (30 + fov), abs=0.01)   # solapan
    assert blind_sector_deg({1: 0, 2: 40, 3: 80, 4: 120, 5: 160, 6: 200, 7: 240, 8: 280, 9: 320}, fov) == 0


def test_corridor_and_point_distance():
    assert corridor_half_extents(0.25, 0.45, 0.10) == pytest.approx((0.225, 0.325))
    assert point_box_distance(0, 0, HW, HL) == 0
    assert point_box_distance(0, 1.0, HW, HL) == pytest.approx(0.675)
    assert point_box_distance(1.0, 1.0, HW, HL) == pytest.approx(math.hypot(0.775, 0.675))


# ------------------------------------------------------------------ time_to_box
def test_head_on_ttc():
    assert time_to_box(0, 2.0, 0, -0.5, HW, HL) == pytest.approx((2.0 - HL) / 0.5)


def test_approaching_but_passing_alongside_never_collides():
    assert time_to_box(1.0, 2.0, 0, -0.5, HW, HL) is None


def test_diagonal_trajectory_that_clips_the_front_edge():
    # x entra al ancho del auto en t=1.55 s (y=0.38, aún fuera); y baja a 0.325 en t=1.6875 s (x=0.156, dentro)
    t = time_to_box(1.0, 1.0, -0.5, -0.4, HW, HL)
    assert t == pytest.approx(1.6875)
    assert abs(1.0 - 0.5 * t) <= HW and 1.0 - 0.4 * t == pytest.approx(HL)


def test_diagonal_trajectory_that_crosses_in_front_never_collides():
    # cuando por fin entra al ancho del auto (t>=1.55 s) ya está a 0.85 m por delante
    assert time_to_box(1.0, 1.0, -0.5, -0.1, HW, HL) is None


def test_inside_returns_zero_and_receding_returns_none():
    assert time_to_box(0.0, 0.1, 0, 0, HW, HL) == 0
    assert time_to_box(0, 2.0, 0, 0.5, HW, HL) is None
    assert time_to_box(0, 2.0, 0, 0, HW, HL) is None          # quieto fuera


def test_side_camera_object_closing_in_x():
    assert time_to_box(2.0, 0.0, -1.0, 0, HW, HL) == pytest.approx(2.0 - HW)


def test_estimate_ttc_horizon_and_risk():
    assert M.estimate_ttc(0, 8.0, 0, -0.5, 0.25, 0.45, 0.10, horizon_s=10) is None       # 15 s > 10
    ttc = M.estimate_ttc(0, 2.0, 0, -1.0, 0.25, 0.45, 0.10, horizon_s=10)
    assert ttc == pytest.approx(1.675)
    assert M.classify_risk(None, 3.0, 1.5) == M.RISK_NONE
    assert M.classify_risk(3.5, 3.0, 1.5) == M.RISK_NONE
    assert M.classify_risk(2.0, 3.0, 1.5) == M.RISK_WARNING
    assert M.classify_risk(1.0, 3.0, 1.5) == M.RISK_CRITICAL
    assert M.classify_risk(0.0, 3.0, 1.5) == M.RISK_CRITICAL


def test_closing_speed_sign():
    assert M.closing_speed(0, 2, 0, -0.5) == pytest.approx(0.5)      # se acerca
    assert M.closing_speed(0, 2, 0, 0.5) == pytest.approx(-0.5)      # se aleja
    assert M.closing_speed(2, 0, 0, 1.0) == pytest.approx(0)         # tangencial


# ------------------------------------------------------------------ velocidad
def samples(vx, vy, n=10, dt=1 / 30, x0=0.0, y0=2.0, noise=0.0, rng=None):
    out = []
    for k in range(n):
        t = k * dt
        nx = rng.gauss(0, noise) if rng else 0
        ny = rng.gauss(0, noise) if rng else 0
        out.append((t, x0 + vx * t + nx, y0 + vy * t + ny))
    return out


def test_fit_velocity_exact_on_linear_motion():
    vx, vy = M.fit_velocity(samples(0.3, -0.6))
    assert (vx, vy) == pytest.approx((0.3, -0.6), abs=1e-9)


def test_fit_velocity_with_noise_is_close():
    import random
    rng = random.Random(3)
    vx, vy = M.fit_velocity(samples(0.3, -0.6, n=15, noise=0.004, rng=rng))
    assert vx == pytest.approx(0.3, abs=0.12) and vy == pytest.approx(-0.6, abs=0.12)


def test_fit_velocity_needs_enough_data():
    assert M.fit_velocity(samples(0.3, -0.6, n=2)) is None
    assert M.fit_velocity(samples(0.3, -0.6, n=5, dt=0.001)) is None        # span < 0.12 s


def test_fit_velocity_drops_stale_samples():
    old = [(0.0, 0.0, 5.0), (0.1, 0.0, 5.0), (0.2, 0.0, 5.0)]             # quieto hace mucho
    new = [(10 + k / 30, 0.0, 2.0 - 0.6 * k / 30) for k in range(10)]
    _, vy = M.fit_velocity(old + new, max_age_s=2.0)
    assert vy == pytest.approx(-0.6, abs=1e-6)


def test_clamp_speed():
    assert M.clamp_speed(3, 4, 10) == (3, 4)
    vx, vy = M.clamp_speed(30, 40, 5)
    assert math.hypot(vx, vy) == pytest.approx(5)


def test_motion_history_window_smoothing_and_order():
    h = M.MotionHistory(window=5, min_samples=3, min_span_s=0.05, max_age_s=2.0, smoothing=0.5, max_speed=5)
    for k in range(12):
        h.add(k / 30, 0.0, 2.0 - 0.6 * k / 30)
    assert len(h) == 5                                        # ventana de N muestras
    assert h.has_velocity and h.vy == pytest.approx(-0.6, abs=1e-6)
    h.add(0.1, 9.9, 9.9)                                      # fuera de orden: se ignora
    assert len(h) == 5 and h.vy == pytest.approx(-0.6, abs=1e-6)
    h.add(11 / 30, 0.0, 2.0)                                  # mismo instante: reemplaza, no duplica
    assert len(h) == 5
