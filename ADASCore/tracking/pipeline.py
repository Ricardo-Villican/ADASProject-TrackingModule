"""
Pipeline del nodo: mensaje VideoFrame (de `webcam_stream_N`) -> tracking -> mensaje TrackedObjects.

Es independiente de eCAL: recibe objetos "tipo VideoFrame" (atributos: objects, timestamp,
frame_number, width, is_metadata_only, ai_fps, inference_ms) y un `publisher` con `send(msg)`.
Eso permite probarlo sin middleware.
"""

from __future__ import annotations

import time
from typing import Callable, Dict, Optional, Set, Tuple

from .clock import ClockAligner
from .codec import build_message
from .config import TrackingConfig
from .models import Observation
from .multi_tracker import MultiCameraTracker


def has_ai_payload(msg) -> bool:
    """Mismo criterio que AIStreamManagerSub._edge_flags: el emisor corre (o relaya) la inferencia."""
    return (bool(getattr(msg, "is_metadata_only", False))
            or getattr(msg, "ai_fps", 0.0) > 0.0
            or getattr(msg, "inference_ms", 0.0) > 0.0
            or len(getattr(msg, "objects", ())) > 0)


def _signature(objects) -> Tuple:
    return tuple(sorted((o.x1, o.y1, o.x2, o.y2, o.cls_id) for o in objects))


class TrackingPipeline:
    def __init__(self, config: Optional[TrackingConfig] = None, publisher=None,
                 clock: Callable[[], float] = time.time,
                 on_warning: Callable[[str], None] = print):
        self.cfg = config or TrackingConfig()
        self.tracker = MultiCameraTracker(self.cfg)
        self.publisher = publisher
        self._clock = clock
        self._warn = on_warning
        self._aligner = ClockAligner()
        self._last_sig: Dict[int, Tuple] = {}
        self._last_accept: Dict[int, float] = {}
        self._warned_no_ai: Set[int] = set()
        self._sequence = 0
        self._latest_t = 0.0
        self.counters = {"processed": 0, "duplicates": 0, "no_ai": 0, "published": 0}

    @property
    def stats(self) -> Dict[str, int]:
        s = dict(self.counters)
        s.update(self.tracker.stats)
        return s

    # ------------------------------------------------------------------ entrada de mensajes
    def process(self, stream_id: int, msg, rx_time: Optional[float] = None):
        """
        Procesa un VideoFrame de la cámara `stream_id`. Devuelve el TrackedObjects publicado,
        o None si el mensaje se ignoró (sin datos de IA o resultado de IA repetido).
        """
        rx = self._clock() if rx_time is None else rx_time

        if not has_ai_payload(msg):
            self.counters["no_ai"] += 1
            if stream_id not in self._warned_no_ai:
                self._warned_no_ai.add(stream_id)
                self._warn(f"⚠️ CAM {stream_id}: el stream no trae detecciones (video crudo sin IA). "
                           f"Se ignora; activa --edge-ai en la cámara o usa el relay (Modo 7).")
            return None

        objects = list(getattr(msg, "objects", ()))
        if self.cfg.dedupe_identical_frames and objects:
            sig = _signature(objects)
            if (sig == self._last_sig.get(stream_id)
                    and rx - self._last_accept.get(stream_id, -1e9) < self.cfg.dedupe_refresh_s):
                # El detector asíncrono puede entregar el MISMO resultado para varios frames:
                # no es información nueva y falsearía la velocidad (movimiento nulo).
                # Pero un objeto realmente quieto (salida cuantizada, p. ej. Hailo) también repite
                # la caja: pasado `dedupe_refresh_s` se acepta igual para que su track no caduque.
                self.counters["duplicates"] += 1
                return None
            self._last_sig[stream_id] = sig
            self._last_accept[stream_id] = rx
        elif not objects:
            self._last_sig.pop(stream_id, None)
            self._last_accept.pop(stream_id, None)

        t = self._aligner.align(stream_id, float(getattr(msg, "timestamp", 0.0)), rx)
        self._latest_t = max(self._latest_t, t)
        observations = [Observation.from_detection(o) for o in objects]

        t0 = time.perf_counter()
        scene = self.tracker.update(stream_id, observations, t,
                                    frame_width=int(getattr(msg, "width", 0)) or None)
        processing_ms = (time.perf_counter() - t0) * 1000.0

        self.counters["processed"] += 1
        return self._publish(scene, source_camera=stream_id,
                             source_frame_number=int(getattr(msg, "frame_number", 0)),
                             source_timestamp=t, processing_ms=processing_ms)

    def heartbeat(self, now: Optional[float] = None):
        """
        Publica la escena sin datos nuevos. Úsalo cuando ninguna cámara envía (para que los IDs
        pasen a PREDICTED / caduquen en los consumidores en lugar de quedarse congelados).
        """
        now = self._clock() if now is None else now
        t = max(self._latest_t, now)
        return self._publish(self.tracker.snapshot(t), source_camera=0, source_timestamp=t)

    # ------------------------------------------------------------------ salida
    def _publish(self, scene, *, source_camera: int, source_frame_number: int = 0,
                 source_timestamp: float = 0.0, processing_ms: float = 0.0):
        self._sequence += 1
        out = build_message(scene, timestamp=self._clock(), sequence=self._sequence,
                            source_camera=source_camera, source_frame_number=source_frame_number,
                            source_timestamp=source_timestamp, processing_ms=processing_ms,
                            algorithm=self.cfg.algorithm, history_window=self.cfg.history_window)
        if self.publisher is not None:
            self.publisher.send(out)
            self.counters["published"] += 1
        return out
