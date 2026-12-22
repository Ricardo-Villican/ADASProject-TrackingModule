import pytest

from tracking import ByteTracker, Observation, TrackingConfig

DT = 1 / 30


def box(cx, cy, w=60, h=120, cls=0, conf=0.9):
    return Observation(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, cls, f"c{cls}", conf,
                       z_m=2.0, lateral_m=0.0, dist_m=2.05, real_width_m=0.45)


def run(tracker, frames, start=0.0):
    """frames: lista de listas de Observation (una por frame). Devuelve [[(local_id, ...)]]"""
    out = []
    for k, obs in enumerate(frames):
        tracks = tracker.update(obs, start + k * DT)
        out.append(tracks)
    return out


def test_id_persists_for_moving_object():
    tr = ByteTracker()
    frames = [[box(100 + 3 * k, 200)] for k in range(100)]
    ids = {t.local_id for tracks in run(tr, frames) for t in tracks}
    assert len(ids) == 1


def test_confirmation_needs_min_hits():
    tr = ByteTracker(TrackingConfig(min_hits=2))
    assert tr.update([box(100, 100)], 0.0) == []
    assert len(tr.update([box(101, 100)], DT)) == 1
    tr1 = ByteTracker(TrackingConfig(min_hits=1))
    assert len(tr1.update([box(100, 100)], 0.0)) == 1


def test_id_survives_short_gap():
    tr = ByteTracker()
    frames = [[box(100 + 2 * k, 200)] for k in range(20)] + [[] for _ in range(5)] \
             + [[box(100 + 2 * k, 200)] for k in range(25, 45)]
    out = run(tr, frames)
    ids = {t.local_id for tracks in out for t in tracks}
    assert len(ids) == 1


def test_new_id_after_lost_buffer_expires():
    tr = ByteTracker(TrackingConfig(lost_buffer_s=1.0))
    frames = [[box(100, 200)] for _ in range(10)] + [[] for _ in range(45)] + [[box(100, 200)] for _ in range(10)]
    first, last, removed = None, None, []
    for k, obs in enumerate(frames):
        tracks = tr.update(obs, k * DT)
        removed += tr.removed_ids
        if tracks and first is None:
            first = tracks[0].local_id
        if tracks:
            last = tracks[0].local_id
    assert first is not None and last != first            # pasó más de 1 s: es un ID distinto
    assert first in removed                               # y el viejo se reportó como borrado


def test_two_objects_crossing_keep_ids():
    tr = ByteTracker()
    frames = []
    for k in range(60):
        a = box(100 + 6 * k, 200, w=80, h=160)          # izquierda -> derecha, caja ancha
        b = box(460 - 6 * k, 330, w=50, h=100)          # derecha -> izquierda, caja angosta
        frames.append([a, b])
    out = run(tr, frames)
    ids_wide = {t.local_id for tracks in out[2:] for t in tracks if (t.obs.x2 - t.obs.x1) > 70}
    ids_narrow = {t.local_id for tracks in out[2:] for t in tracks if (t.obs.x2 - t.obs.x1) < 60}
    assert len(ids_wide) == 1 and len(ids_narrow) == 1 and ids_wide != ids_narrow


def test_person_does_not_take_over_car_track():
    tr = ByteTracker(TrackingConfig(lost_buffer_s=5.0))
    run(tr, [[box(200, 200, w=200, h=100, cls=2)] for _ in range(10)])
    car_id = tr.update([box(200, 200, w=200, h=100, cls=2)], 10 * DT)[0].local_id
    out = run(tr, [[box(200, 200, w=200, h=100, cls=0)] for _ in range(5)], start=11 * DT)
    person_ids = {t.local_id for tracks in out for t in tracks}
    assert car_id not in person_ids


def test_class_flicker_inside_family_keeps_id():
    tr = ByteTracker()
    frames = [[box(200 + k, 200, w=160, h=100, cls=(2 if k % 2 else 7))] for k in range(30)]
    ids = {t.local_id for tracks in run(tr, frames) for t in tracks}
    assert len(ids) == 1


def test_label_is_majority_vote():
    tr = ByteTracker()
    classes = [2] * 8 + [7, 7] + [2] * 4
    out = run(tr, [[box(200, 200, w=160, h=100, cls=c)] for c in classes])
    assert out[-1][0].cls_id == 2


def test_low_confidence_boxes_keep_track_but_cannot_start_one():
    tr = ByteTracker(TrackingConfig(algorithm="bytetrack"))
    out = run(tr, [[box(100 + k, 200, conf=0.9)] for k in range(10)])
    tid = out[-1][0].local_id
    # la IA baja la confianza a 0.3 (entre low=0.1 y high=0.5): la 2.ª pasada conserva el ID
    out = run(tr, [[box(110 + k, 200, conf=0.3)] for k in range(10)], start=10 * DT)
    assert all(tracks and tracks[0].local_id == tid for tracks in out)
    # ...pero una caja de baja confianza sola NO crea un track
    tr2 = ByteTracker()
    out = run(tr2, [[box(300, 300, conf=0.3)] for _ in range(10)])
    assert all(not tracks for tracks in out)


def test_sort_mode_starts_tracks_from_any_usable_detection():
    tr = ByteTracker(TrackingConfig(algorithm="sort"))
    out = run(tr, [[box(300, 300, conf=0.3)] for _ in range(5)])
    assert out[-1] and out[-1][0].local_id > 0


def test_detections_below_low_threshold_are_ignored():
    tr = ByteTracker()
    out = run(tr, [[box(300, 300, conf=0.05)] for _ in range(5)])
    assert all(not tracks for tracks in out) and tr.num_tracks == 0


def test_invalid_boxes_are_ignored():
    tr = ByteTracker()
    bad = Observation(10, 10, 10, 50, 0, "x", 0.9, 1, 0, 1, 0)
    assert tr.update([bad], 0.0) == [] and tr.num_tracks == 0


def test_local_ids_are_unique_and_increasing():
    tr = ByteTracker()
    out = run(tr, [[box(100, 100), box(400, 300, w=90, h=90)] for _ in range(5)])
    ids = sorted({t.local_id for tracks in out for t in tracks})
    assert ids == [1, 2]
