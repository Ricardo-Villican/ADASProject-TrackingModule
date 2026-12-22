"""Pipeline del nodo: VideoFrame (simulado) -> tracking -> TrackedObjects (Protobuf)."""

import math
from types import SimpleNamespace

import pytest

from sim import FRAME_W, project, orbit
from tracking import TrackingConfig
from tracking.codec import object_from_proto
from tracking.pipeline import TrackingPipeline, has_ai_payload
from protos import TrackedObjects_pb2 as pb


class FakePublisher:
    def __init__(self):
        self.sent = []

    def send(self, msg):
        self.sent.append(msg)


def frame(objects, ts, n=0, ai=True, width=FRAME_W, metadata_only=True):
    return SimpleNamespace(objects=objects, timestamp=ts, frame_number=n, width=width,
                           is_metadata_only=metadata_only and ai, ai_fps=30.0 if ai else 0.0,
                           inference_ms=10.0 if ai else 0.0)


def feed(pipe, cam, objects, t, n=0):
    """Entrega un frame como lo haría el nodo: el instante de recepción avanza con el tiempo."""
    return pipe.process(cam, frame(objects, t, n), rx_time=t + 0.004)


def make(cfg=None, clock=None):
    warnings = []
    pub = FakePublisher()
    pipe = TrackingPipeline(cfg, publisher=pub, clock=clock or (lambda: 1000.0), on_warning=warnings.append)
    return pipe, pub, warnings


def test_has_ai_payload_criteria():
    assert has_ai_payload(frame([], 0.0))
    assert not has_ai_payload(frame([], 0.0, ai=False))
    assert has_ai_payload(SimpleNamespace(objects=[project(0.0, 2.0, 1)]))


def test_stream_without_ai_is_ignored_with_a_single_warning():
    pipe, pub, warnings = make()
    for k in range(5):
        assert pipe.process(1, frame([], k / 30, k, ai=False)) is None
    assert pub.sent == [] and len(warnings) == 1 and "CAM 1" in warnings[0]
    assert pipe.stats["no_ai"] == 5


def test_identical_detector_results_are_not_counted_twice():
    pipe, pub, _ = make()
    det = [project(0.0, 2.0, 1)]
    assert feed(pipe, 1, det, 0.00, 1) is not None
    assert feed(pipe, 1, det, 0.03, 2) is None            # el detector asíncrono repitió el resultado
    assert feed(pipe, 1, [project(0.01, 2.0, 1)], 0.06, 3) is not None
    assert pipe.stats["duplicates"] == 1 and len(pub.sent) == 2


def test_message_fields_and_protobuf_roundtrip():
    pipe, pub, _ = make(clock=lambda: 1234.5)
    out = None
    for k in range(20):
        t = k / 30
        out = feed(pipe, 2, [project(0.0, -2.0 + 0.5 * t, 2, 0)], t, 100 + k) or out
    msg = pb.TrackedObjects.FromString(out.SerializeToString())
    assert msg.sequence == len(pub.sent) and msg.source_camera == 2
    assert msg.source_frame_number == 119 and msg.algorithm == "bytetrack"
    assert msg.timestamp == 1234.5 and msg.history_window == pipe.cfg.history_window
    assert len(msg.objects) == 1
    o = object_from_proto(msg.objects[0])
    assert o.track_id == 1 and o.label == "Peaton" and o.visible
    assert o.vy > 0.3                                             # objeto detrás del ego (cámara 2): se acerca a ~0.5 m/s en +y
    assert o.ttc_s is not None and o.ttc_s > 0 and o.risk in (0, 1, 2)


def test_ttc_none_is_encoded_as_negative_and_decoded_back():
    pipe, _, _ = make()
    out = None
    for k in range(4):                                           # objeto quieto: confirmado, sin TTC
        out = feed(pipe, 1, [project(0.0, 2.0 + 0.001 * k, 1)], k / 30, k + 1)
    assert out.objects[0].ttc_s == -1.0
    assert object_from_proto(out.objects[0]).ttc_s is None


def test_heartbeat_publishes_predicted_scene_without_new_frames():
    pipe, pub, _ = make()
    for k in range(10):
        feed(pipe, 1, [project(0.01 * k, 2.0, 1, 0)], k / 30, k + 1)      # leve movimiento: sin él el dedupe lo descarta
    hb = pipe.heartbeat(now=0.3 + 0.8)                           # 0.8 s sin datos
    assert hb.source_camera == 0 and len(hb.objects) == 1
    assert hb.objects[0].state == pb.TRACK_STATE_PREDICTED
    assert hb.objects[0].seconds_since_seen == pytest.approx(0.8, abs=0.15)
    assert pipe.heartbeat(now=0.3 + 3.0).objects == []           # > predict_report_s: ya no se publica
    assert hb.sequence < pub.sent[-1].sequence


def test_camera_clock_offsets_still_give_one_global_id():
    """Cada nodo edge tiene su reloj: el ClockAligner debe absorber el desfase entre cámaras."""
    offsets = {1: 0.0, 3: 500.0}                                 # la cámara 3 va 500 s adelantada
    cfg = TrackingConfig(camera_yaws_deg={1: 0.0, 3: 90.0})
    state = {"now": 0.0}
    pipe, pub, _ = make(cfg, clock=lambda: state["now"])
    traj = orbit(2.0, -10, 15)
    ids = set()
    for k in range(int(8 * 30)):
        t = k / 30
        state["now"] = t
        for cam in (1, 3):
            p = project(*traj(t), cam, 0, yaws=cfg.camera_yaws_deg)
            out = pipe.process(cam, frame([p] if p else [], t + offsets[cam], k), rx_time=t + 0.005)
            if out is not None:
                ids.update(o.track_id for o in out.objects if o.state == pb.TRACK_STATE_VISIBLE)
    assert ids == {1}


def test_scene_is_sorted_by_risk_then_ttc():
    pipe, _, _ = make()
    out = None
    for k in range(25):
        t = k / 30
        near = project(0.0, 1.2 - 0.9 * t, 1, 0)                 # se acerca rápido, corredor del ego
        far = project(0.6, 3.0, 1, 0)
        out = feed(pipe, 1, [near, far], t, k) or out
    risks = [o.risk for o in out.objects]
    assert risks == sorted(risks, reverse=True)
    assert out.objects[0].track_id != out.objects[-1].track_id or len(out.objects) == 1


def test_static_object_with_repeated_boxes_does_not_expire():
    """Salida cuantizada (Hailo): un objeto quieto repite la caja exacta; su track no debe caducar."""
    pipe, _, _ = make()
    det = [project(0.2, 2.0, 1, 0)]
    scenes = []
    for k in range(90):                                          # 3 s con la misma caja cada frame
        out = feed(pipe, 1, det, k / 30, k + 1)
        if out is not None:
            scenes.append(out)
    assert pipe.stats["duplicates"] > 0
    assert scenes[-1].objects and scenes[-1].objects[0].state == pb.TRACK_STATE_VISIBLE
    assert pipe.stats["created"] == 1
