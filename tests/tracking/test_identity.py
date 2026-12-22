"""IDs globales entre cámaras (el requisito principal: el objeto conserva su ID al cambiar de cámara)."""

import math

import pytest

from sim import FRAME_W, YAWS, line, orbit, project, simulate
from tracking import MultiCameraTracker, TrackingConfig


# ------------------------------------------------------------------ traspaso entre cámaras
def test_object_orbiting_the_car_keeps_its_id_from_front_to_right_camera():
    res = simulate([(0, orbit(1.5, -40, 20))], seconds=8)
    assert res.ids(0) == [1]
    assert res.cams(0) == [1, 4]
    assert res.stats["created"] == 1 and res.stats["handoffs"] == 1


def test_two_same_class_objects_crossing_together_keep_their_own_ids():
    res = simulate([(0, orbit(1.2, -40, 20)), (0, orbit(2.2, -35, 20))], seconds=8)
    assert len(res.ids(0)) == 1 and len(res.ids(1)) == 1
    assert res.ids(0) != res.ids(1)
    assert res.stats["created"] == 2


def test_straight_pass_along_the_side_keeps_one_id_across_three_cameras():
    res = simulate([(0, line(-1.2, 4.0, 0.0, -0.8))], seconds=10)
    assert len(res.ids(0)) == 1
    assert res.cams(0) == [1, 3, 2]
    assert res.stats["handoffs"] == 2 and res.stats["created"] == 1


def test_camera_path_and_handoffs_are_reported():
    res = simulate([(0, line(-1.2, 4.0, 0.0, -0.8))], seconds=10)
    last = [s for _, sc in res.scenes for s in sc if s.visible][-1]
    assert last.camera_path == (1, 3, 2) and last.camera_handoffs == 2


def test_handoff_works_in_reverse_direction():
    res = simulate([(0, orbit(1.5, 130, -20))], seconds=8)       # derecha -> frente
    assert len(res.ids(0)) == 1 and res.cams(0) == [4, 1]


def test_vehicle_class_keeps_id_too():
    # Un auto (1.8 m) es ancho: su caja sigue recortada por el borde más tiempo al entrar a la
    # siguiente cámara, así que la espera por una medición fiable debe cubrirlo con los valores por defecto.
    res = simulate([(2, orbit(2.5, -40, 15))], seconds=10)
    assert len(res.ids(0)) == 1 and res.stats["handoffs"] >= 1



def test_measurement_noise_does_not_break_the_handoff():
    for seed in range(5):
        res = simulate([(0, orbit(1.5, -40, 20))], seconds=8, noise_px=1.5, seed=seed)
        assert len(res.ids(0)) == 1, f"seed {seed}: ids={res.ids(0)}"


# ------------------------------------------------------------------ cuándo NO se debe heredar el ID
def test_object_that_reappears_after_max_gap_is_a_new_identity():
    # sale de la cámara 1 y vuelve a entrar por la misma cámara 6 s después (> max_gap 4 s)
    traj = lambda t: None if 2.0 < t < 8.0 else (0.0, 2.0)          # noqa: E731
    res = simulate([(0, traj)], seconds=10)
    assert len(res.ids(0)) == 2
    assert res.stats["expired"] >= 1


def test_object_back_within_max_gap_recovers_its_id():
    traj = lambda t: None if 2.0 < t < 4.0 else (0.0, 2.0)          # noqa: E731  (2 s fuera)
    res = simulate([(0, traj)], seconds=6)
    assert len(res.ids(0)) == 1


def test_different_class_does_not_inherit_the_id():
    person = line(-1.2, 4.0, 0.0, -0.8, t_off=4.0)
    car = line(-1.2, 0.0, 0.0, -0.8, t_on=5.0)                      # aparece donde saldría la persona
    res = simulate([(0, person), (2, car)], seconds=9)
    assert set(res.ids(0)).isdisjoint(res.ids(1))


def test_unrelated_new_object_far_from_prediction_gets_a_new_id():
    a = orbit(1.5, -40, 20)
    b = line(2.5, -2.0, 0.0, 0.0, t_on=4.0)                          # otra persona quieta, lejos de la órbita
    res = simulate([(0, a), (0, b)], seconds=8)
    assert set(res.ids(0)).isdisjoint(res.ids(1))


# ------------------------------------------------------------------ solape de cámaras (sin duplicados)
OVERLAP_YAWS = {1: 0.0, 2: 30.0}


def test_overlapping_cameras_do_not_duplicate_a_static_object():
    # rumbo -15° (izquierda) está dentro del FOV de AMBAS cámaras (cada una cubre ±24.6°)
    phi = math.radians(-15)
    res = simulate([(0, lambda t: (2.0 * math.sin(phi), 2.0 * math.cos(phi)))], seconds=2, yaws=OVERLAP_YAWS)
    assert res.stats["created"] == 1 and res.stats["merges"] >= 1
    assert len(res.ids(0)) == 1


def test_overlapping_cameras_do_not_duplicate_a_moving_object():
    res = simulate([(0, orbit(2.0, -20, 10))], seconds=6, yaws=OVERLAP_YAWS)
    assert len(res.ids(0)) == 1 and res.stats["created"] == 1


def test_merge_can_be_disabled():
    cfg = TrackingConfig(merge_radius_m=0.0)
    phi = math.radians(-15)
    res = simulate([(0, lambda t: (2.0 * math.sin(phi), 2.0 * math.cos(phi)))], seconds=2,
                   yaws=OVERLAP_YAWS, config=cfg)
    assert res.stats["created"] == 2


def test_two_distinct_objects_in_the_overlap_zone_stay_distinct():
    a = lambda t: (2.0 * math.sin(math.radians(-10)), 2.0 * math.cos(math.radians(-10)))    # noqa: E731
    b = lambda t: (2.0 * math.sin(math.radians(-22)), 2.0 * math.cos(math.radians(-22)))    # noqa: E731
    res = simulate([(0, a), (0, b)], seconds=2, yaws=OVERLAP_YAWS)
    assert res.stats["created"] == 2


# ------------------------------------------------------------------ escena publicada
def test_predicted_state_is_reported_then_dropped_but_identity_survives():
    traj = lambda t: (0.0, 2.0) if t < 2.0 else None                  # noqa: E731
    res = simulate([(0, traj)], seconds=5.5)
    scene_at = lambda sec: min(res.scenes, key=lambda p: abs(p[0] - sec))[1]    # noqa: E731
    visible = scene_at(1.9)
    assert visible and visible[0].visible and visible[0].seconds_since_seen == 0
    predicted = scene_at(2.8)                                          # 0.8 s fuera de vista
    assert predicted and not predicted[0].visible and predicted[0].local_track_id == 0
    assert predicted[0].seconds_since_seen == pytest.approx(0.8, abs=0.1)
    assert predicted[0].track_id == visible[0].track_id
    assert predicted[0].box == (0, 0, 0, 0)
    assert scene_at(4.0) == []                                         # > predict_report_s: ya no se publica
    assert res.tracker.stats["active_ids"] == 1                        # ...pero el ID sigue vivo (max_gap 4 s)
    assert res.tracker.stats["expired"] == 0
    # pasados max_gap_s (4 s sin verse, desde t=2.0) la identidad expira
    later = simulate([(0, traj)], seconds=7)
    assert later.tracker.stats["active_ids"] == 0 and later.tracker.stats["expired"] == 1


def test_scene_is_sorted_most_dangerous_first():
    far = line(0.0, 3.0, 0.0, 0.0)                                     # quieto lejos
    near = line(0.0, 2.0, 0.0, -1.0)                                   # viene de frente rápido
    res = simulate([(0, far), (0, near)], seconds=1.2)
    scene = res.scenes[-1][1]
    assert len(scene) == 2 and scene[0].risk >= scene[1].risk
    assert scene[0].ttc_s is not None


# ------------------------------------------------------------------ movimiento y TTC (de punta a punta)
def test_approaching_object_has_correct_velocity_and_ttc():
    res = simulate([(0, line(0.0, 2.5, 0.0, -0.5))], seconds=3.0)
    o = res.scenes[-1][1][0]
    assert o.vy == pytest.approx(-0.5, abs=0.03) and abs(o.vx) < 0.03
    assert o.closing_speed_mps == pytest.approx(0.5, abs=0.03)
    expected = (o.y - 0.325) / 0.5
    assert o.ttc_s == pytest.approx(expected, abs=0.15)
    assert o.history_samples == 10 and abs(abs(o.heading_deg) - 180) < 3      # hacia atrás (±180)


def test_risk_escalates_as_the_object_gets_closer():
    res = simulate([(0, line(0.0, 2.5, 0.0, -0.5))], seconds=3.0)
    risks = [sc[0].risk for _, sc in res.scenes if sc and sc[0].ttc_s is not None]
    assert risks[0] == 0 and risks[-1] == 2 and 1 in risks
    assert risks == sorted(risks)                                      # nunca baja mientras se acerca


def test_object_passing_alongside_has_no_collision_course():
    res = simulate([(0, line(0.5, 2.5, 0.0, -0.5))], seconds=2.5)       # 0.5 m al costado: sigue en el FOV
    o = res.scenes[-1][1][0]
    assert o.closing_speed_mps > 0.1               # se acerca en rango...
    assert o.ttc_s is None and o.risk == 0         # ...pero pasa por el costado: sin colisión


def test_receding_object_has_no_ttc():
    res = simulate([(0, line(0.0, 1.0, 0.0, 0.5))], seconds=2.0)
    o = res.scenes[-1][1][0]
    assert o.vy > 0.4 and o.ttc_s is None and o.closing_speed_mps < 0


def test_static_object_has_zero_velocity_and_no_ttc():
    res = simulate([(0, line(0.5, 2.0, 0.0, 0.0))], seconds=2.0)
    o = res.scenes[-1][1][0]
    assert o.speed_mps < 0.03 and o.ttc_s is None


def test_ttc_is_continuous_across_a_camera_handoff():
    # un objeto que se acerca radialmente al auto desde atrás-izquierda pasando por la cámara 3 (izquierda)
    res = simulate([(0, line(-3.0, 0.0, 0.7, 0.0))], seconds=3.0)
    o = res.scenes[-1][1][0]
    assert o.camera_id == 3 and o.vx == pytest.approx(0.7, abs=0.06)
    assert o.ttc_s == pytest.approx((abs(o.x) - 0.225) / 0.7, abs=0.2)


def test_no_velocity_until_enough_samples():
    res = simulate([(0, line(0.0, 2.5, 0.0, -0.5))], seconds=0.12)
    o = [s for _, sc in res.scenes for s in sc][-1]
    assert o.history_samples < 3 and o.ttc_s is None and o.speed_mps == 0


# ------------------------------------------------------------------ uso directo con detecciones
def test_accepts_detection_like_objects_via_duck_typing():
    from types import SimpleNamespace
    o = project(0.0, 2.0, 1, 0)
    det = SimpleNamespace(x1=o.x1, y1=o.y1, x2=o.x2, y2=o.y2, cls_id=0, label="Peaton", conf=0.9,
                          z_m=o.z_m, lateral_m=o.lateral_m, dist_m=o.dist_m, real_width_m=0.45)
    tr = MultiCameraTracker()
    for k in range(5):
        scene = tr.update(1, [det], k / 30, frame_width=FRAME_W)
    assert len(scene) == 1 and scene[0].label == "Peaton"


def test_timestamps_going_backwards_are_clamped():
    tr = MultiCameraTracker()
    o = project(0.0, 2.0, 1, 0)
    tr.update(1, [o], 1.0)
    tr.update(1, [o], 0.5)                    # reloj retrocede: no debe romper nada
    assert tr.stats["created"] == 1
