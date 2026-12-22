"""TrackedObject <-> Protobuf (protos/TrackedObjects.proto)."""

from __future__ import annotations

from typing import Optional, Sequence

from protos import TrackedObjects_pb2 as pb

from .models import TrackedObject

_RISK_TO_PB = {0: pb.COLLISION_RISK_NONE, 1: pb.COLLISION_RISK_WARNING, 2: pb.COLLISION_RISK_CRITICAL}
_PB_TO_RISK = {v: k for k, v in _RISK_TO_PB.items()}


def fill_object(dst, o: TrackedObject):
    """Copia un TrackedObject al mensaje Protobuf `dst` (pb.TrackedObject)."""
    dst.track_id = o.track_id
    dst.camera_id = o.camera_id
    dst.local_track_id = o.local_track_id
    dst.cls_id = o.cls_id
    dst.label = o.label
    dst.conf = o.conf
    dst.state = pb.TRACK_STATE_VISIBLE if o.visible else pb.TRACK_STATE_PREDICTED
    dst.x1, dst.y1, dst.x2, dst.y2 = o.box
    dst.position.x, dst.position.y = o.x, o.y
    dst.dist_m = o.dist_m
    dst.velocity.x, dst.velocity.y = o.vx, o.vy
    dst.speed_mps = o.speed_mps
    dst.heading_deg = o.heading_deg
    dst.closing_speed_mps = o.closing_speed_mps
    dst.ttc_s = o.ttc_s if o.ttc_s is not None else -1.0
    dst.risk = _RISK_TO_PB.get(o.risk, pb.COLLISION_RISK_NONE)
    dst.history_samples = o.history_samples
    dst.age_s = o.age_s
    dst.seconds_since_seen = o.seconds_since_seen
    dst.camera_handoffs = o.camera_handoffs
    dst.camera_path.extend(o.camera_path)
    return dst


def build_message(scene: Sequence[TrackedObject], *, timestamp: float, sequence: int,
                  source_camera: int = 0, source_frame_number: int = 0,
                  source_timestamp: float = 0.0, processing_ms: float = 0.0,
                  algorithm: str = "bytetrack", history_window: int = 0) -> "pb.TrackedObjects":
    msg = pb.TrackedObjects()
    msg.timestamp = timestamp
    msg.sequence = sequence
    msg.source_camera = source_camera
    msg.source_frame_number = source_frame_number
    msg.source_timestamp = source_timestamp
    msg.processing_ms = processing_ms
    msg.algorithm = algorithm
    msg.history_window = history_window
    for obj in scene:
        fill_object(msg.objects.add(), obj)
    return msg


def object_from_proto(p) -> TrackedObject:
    """Reconstruye un TrackedObject desde el Protobuf (para consumidores: BEV, listener, pruebas)."""
    return TrackedObject(
        track_id=p.track_id, camera_id=p.camera_id, local_track_id=p.local_track_id,
        cls_id=p.cls_id, label=p.label, conf=p.conf, visible=(p.state == pb.TRACK_STATE_VISIBLE),
        box=(p.x1, p.y1, p.x2, p.y2), x=p.position.x, y=p.position.y, dist_m=p.dist_m,
        vx=p.velocity.x, vy=p.velocity.y, speed_mps=p.speed_mps, heading_deg=p.heading_deg,
        closing_speed_mps=p.closing_speed_mps,
        ttc_s=p.ttc_s if p.ttc_s >= 0 else None,
        risk=_PB_TO_RISK.get(p.risk, 0), history_samples=p.history_samples, age_s=p.age_s,
        seconds_since_seen=p.seconds_since_seen, camera_handoffs=p.camera_handoffs,
        camera_path=tuple(p.camera_path),
    )
