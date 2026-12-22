"""
Fachada del módulo: ByteTrack por cámara + IDs globales entre cámaras + movimiento y TTC.

Uso con las detecciones de AsyncADASDetector (el mismo tipo `Detection` que devuelve `get()`):

    tracker = MultiCameraTracker()
    ...
    detections, age = detector.get(stream_id)               # AsyncADASDetector
    scene = tracker.update(stream_id, detections, time.time())
    for obj in scene:                                        # TrackedObject
        print(obj.track_id, obj.camera_id, obj.ttc_s)

`update` devuelve la ESCENA completa (todas las cámaras), no solo la cámara que se actualizó.
No es thread-safe: usa un único hilo (el nodo `main_tracker.py` lo hace así).
"""

from __future__ import annotations

from dataclasses import replace
from typing import Dict, List, Optional, Sequence

from .byte_tracker import ByteTracker
from .config import TrackingConfig
from .identity import GlobalIdentityManager
from .models import Observation, TrackedObject


class MultiCameraTracker:
    def __init__(self, config: Optional[TrackingConfig] = None):
        self.cfg = config or TrackingConfig()
        self._trackers: Dict[int, ByteTracker] = {}
        self._identities = GlobalIdentityManager(self.cfg)
        self._last_ts: Dict[int, float] = {}

    @property
    def stats(self) -> Dict[str, int]:
        s = dict(self._identities.stats)
        s["active_ids"] = self._identities.num_identities
        s["local_tracks"] = sum(t.num_tracks for t in self._trackers.values())
        return s

    def update(self, stream_id: int, detections: Sequence, timestamp: float,
               frame_width: Optional[int] = None) -> List[TrackedObject]:
        """
        Procesa las detecciones de un frame de la cámara `stream_id`.

        detections: `Detection` de adas_geometry, `DetectedObject` del Protobuf u `Observation`.
        timestamp:  instante del frame en un reloj común a TODAS las cámaras (segundos). Debe ser
                    no decreciente por cámara.
        frame_width: ancho del frame en píxeles. Con él se detectan las cajas recortadas por el
                    borde (distancia no fiable). Sin él, no se hace esa detección.
        """
        timestamp = max(timestamp, self._last_ts.get(stream_id, float("-inf")))
        self._last_ts[stream_id] = timestamp

        observations = [d if isinstance(d, Observation) else Observation.from_detection(d)
                        for d in detections]
        if frame_width:
            m = self.cfg.edge_margin_px
            observations = [replace(o, truncated=(o.x1 <= m or o.x2 >= frame_width - 1 - m))
                            for o in observations]
        tracker = self._trackers.get(stream_id)
        if tracker is None:
            tracker = self._trackers[stream_id] = ByteTracker(self.cfg)

        tracks = tracker.update(observations, timestamp)
        self._identities.update(stream_id, timestamp, tracks, tracker.removed_ids)
        return self._identities.snapshot(timestamp)

    def snapshot(self, now: float) -> List[TrackedObject]:
        """Escena en el instante `now` sin procesar detecciones nuevas."""
        return self._identities.snapshot(now)
