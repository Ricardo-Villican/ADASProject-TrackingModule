"""
ByteTrack / SORT por cámara (IDs locales persistentes dentro de UNA cámara).

ByteTrack (Zhang et al., ECCV 2022):
    1. Las detecciones se parten en "altas" (conf >= track_high_thresh) y "bajas".
    2. Asociación 1: tracks (activos + perdidos) <-> detecciones ALTAS por IoU.
    3. Asociación 2: tracks activos que sobraron <-> detecciones BAJAS (recupera objetos que la
       IA dejó de ver con confianza, p. ej. oclusiones parciales).
    4. Los tracks sin confirmar se asocian con las altas que sobraron; solo las altas con
       conf >= new_track_thresh pueden iniciar un track nuevo.
    5. Un track perdido se conserva `lost_buffer_s` segundos antes de borrarse.

SORT (`algorithm="sort"`): una sola asociación con todas las detecciones, sin 2.ª pasada.

Diferencias con la referencia:
    * Implementación propia con numpy (sin lap/scipy/torch: la imagen adas:pi5 no los trae).
    * El buffer de perdidos se mide en segundos (la cadencia de la IA cambia con el hardware).
    * Una caja solo se asocia a un track de su misma familia de clase (persona / vehículo /
      moto / animal / objeto): evita que una persona herede el ID de un auto, pero tolera el
      parpadeo auto <-> camión <-> autobús típico de YOLO.
"""

from __future__ import annotations

from enum import IntEnum
from typing import Dict, List, Optional, Sequence

import numpy as np

from .assignment import linear_assignment
from .config import TrackingConfig
from .kalman import KalmanBoxFilter, tlbr_to_xyah, xyah_to_tlbr
from .models import Observation

# Familias de clase COCO que pueden intercambiarse sin cambiar de objeto.
_CLASS_FAMILY = {0: "person", 2: "vehicle", 5: "vehicle", 7: "vehicle", 3: "moto",
                 15: "animal", 16: "animal", 39: "object"}


def class_family(cls_id: int):
    return _CLASS_FAMILY.get(int(cls_id), int(cls_id))


def classes_compatible(a: int, b: int) -> bool:
    return class_family(a) == class_family(b)


class TrackState(IntEnum):
    TRACKED = 1
    LOST = 2
    REMOVED = 3


class Track:
    """Un objeto seguido dentro de una cámara."""

    def __init__(self, obs: Observation, mean: np.ndarray, cov: np.ndarray, timestamp: float):
        self.mean = mean
        self.cov = cov
        self.state = TrackState.TRACKED
        self.activated = False
        self.local_id = 0                    # se asigna al confirmar (como en ByteTrack)
        self.hits = 1
        self.start_time = timestamp
        self.last_time = timestamp
        self.obs = obs                       # última observación asociada
        self._cls_votes: Dict[int, float] = {obs.cls_id: obs.conf}
        self._labels: Dict[int, str] = {obs.cls_id: obs.label}

    # ------------------------------------------------------------------ propiedades
    @property
    def tlbr(self) -> np.ndarray:
        return xyah_to_tlbr(self.mean)

    @property
    def cls_id(self) -> int:
        """Clase por voto ponderado por confianza durante toda la vida del track."""
        return max(self._cls_votes, key=self._cls_votes.get)

    @property
    def label(self) -> str:
        return self._labels.get(self.cls_id, self.obs.label)

    # ------------------------------------------------------------------ ciclo de vida
    def predict(self, kf: KalmanBoxFilter) -> None:
        if self.state != TrackState.TRACKED:
            self.mean[7] = 0.0               # un track perdido no sigue creciendo/encogiéndose
        self.mean, self.cov = kf.predict(self.mean, self.cov)

    def update(self, kf: KalmanBoxFilter, obs: Observation, timestamp: float) -> None:
        self.mean, self.cov = kf.update(self.mean, self.cov, tlbr_to_xyah(obs.tlbr))
        self.state = TrackState.TRACKED
        self.hits += 1
        self.last_time = timestamp
        self.obs = obs
        self._cls_votes[obs.cls_id] = self._cls_votes.get(obs.cls_id, 0.0) + obs.conf
        self._labels[obs.cls_id] = obs.label


def iou_matrix(boxes_a: np.ndarray, boxes_b: np.ndarray) -> np.ndarray:
    """IoU entre dos conjuntos de cajas tlbr (n x 4, m x 4) -> (n x m)."""
    if len(boxes_a) == 0 or len(boxes_b) == 0:
        return np.zeros((len(boxes_a), len(boxes_b)))
    a = boxes_a[:, None, :]
    b = boxes_b[None, :, :]
    iw = np.clip(np.minimum(a[..., 2], b[..., 2]) - np.maximum(a[..., 0], b[..., 0]), 0, None)
    ih = np.clip(np.minimum(a[..., 3], b[..., 3]) - np.maximum(a[..., 1], b[..., 1]), 0, None)
    inter = iw * ih
    area_a = (a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1])
    area_b = (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1])
    union = area_a + area_b - inter
    return np.where(union > 0, inter / np.maximum(union, 1e-12), 0.0)


def association_cost(tracks: Sequence[Track], observations: Sequence[Observation]) -> np.ndarray:
    """Coste = 1 - IoU; 1.0 (nunca asociable) entre clases de familias distintas."""
    if not tracks or not observations:
        return np.zeros((len(tracks), len(observations)))
    boxes_t = np.stack([t.tlbr for t in tracks])
    boxes_o = np.asarray([o.tlbr for o in observations], dtype=np.float64)
    cost = 1.0 - iou_matrix(boxes_t, boxes_o)
    for i, t in enumerate(tracks):
        for j, o in enumerate(observations):
            if not classes_compatible(t.cls_id, o.cls_id):
                cost[i, j] = 1.0
    return cost


class ByteTracker:
    def __init__(self, config: Optional[TrackingConfig] = None):
        self.cfg = config or TrackingConfig()
        self._kf = KalmanBoxFilter()
        self._tracked: List[Track] = []      # TRACKED: confirmados y sin confirmar
        self._lost: List[Track] = []
        self._next_id = 1
        self.frame_id = 0
        self.removed_ids: List[int] = []     # IDs locales borrados en el último update()

    # ------------------------------------------------------------------ API
    @property
    def num_tracks(self) -> int:
        return len(self._tracked) + len(self._lost)

    def update(self, observations: Sequence[Observation], timestamp: float) -> List[Track]:
        """
        Procesa las detecciones de UN frame. Devuelve los tracks CONFIRMADOS que recibieron una
        detección en este frame. Los IDs locales borrados quedan en `self.removed_ids`.
        """
        cfg = self.cfg
        self.frame_id += 1
        self.removed_ids = []
        two_pass = cfg.algorithm == "bytetrack"

        usable = [o for o in observations if o.valid and o.conf >= cfg.track_low_thresh]
        if two_pass:
            high = [o for o in usable if o.conf >= cfg.track_high_thresh]
            low = [o for o in usable if o.conf < cfg.track_high_thresh]
            new_thresh = cfg.new_track_thresh
        else:                                # SORT: todas las detecciones, una sola pasada
            high, low = usable, []
            new_thresh = cfg.track_low_thresh

        confirmed = [t for t in self._tracked if t.activated]
        unconfirmed = [t for t in self._tracked if not t.activated]
        pool = confirmed + self._lost
        for t in pool + unconfirmed:
            t.predict(self._kf)

        updated: List[Track] = []
        still_tracked: List[Track] = []
        lost_now: List[Track] = []

        # ---- Asociación 1: pool <-> detecciones altas
        cost = association_cost(pool, high)
        matches, u_pool, u_high = linear_assignment(cost, cfg.match_thresh)
        for ti, di in matches:
            self._apply(pool[ti], high[di], timestamp, updated, still_tracked)

        # ---- Asociación 2: tracks activos que sobraron <-> detecciones bajas
        remaining = [pool[i] for i in u_pool if pool[i].state == TrackState.TRACKED]
        if low and remaining:
            cost = association_cost(remaining, low)
            matches2, u_rem, _ = linear_assignment(cost, cfg.low_match_thresh)
            for ti, di in matches2:
                self._apply(remaining[ti], low[di], timestamp, updated, still_tracked)
            remaining = [remaining[i] for i in u_rem]
        for t in remaining:
            t.state = TrackState.LOST
            lost_now.append(t)

        # ---- Tracks sin confirmar <-> altas que sobraron
        left_high = [high[i] for i in u_high]
        cost = association_cost(unconfirmed, left_high)
        matches3, u_unconf, u_left = linear_assignment(cost, cfg.unconfirmed_match_thresh)
        for ti, di in matches3:
            self._apply(unconfirmed[ti], left_high[di], timestamp, updated, still_tracked)
        # los sin confirmar que no encontraron detección se descartan (nunca llegaron a tener ID)

        # ---- Tracks nuevos
        for di in u_left:
            obs = left_high[di]
            if obs.conf < new_thresh:
                continue
            mean, cov = self._kf.initiate(tlbr_to_xyah(obs.tlbr))
            track = Track(obs, mean, cov, timestamp)
            self._maybe_activate(track)
            still_tracked.append(track)
            if track.activated:
                updated.append(track)

        # ---- Perdidos: los viejos se borran
        carried_lost = [t for t in self._lost if t.state == TrackState.LOST]
        keep_lost: List[Track] = []
        for t in carried_lost + lost_now:
            if timestamp - t.last_time > cfg.lost_buffer_s:
                t.state = TrackState.REMOVED
                if t.activated:
                    self.removed_ids.append(t.local_id)
            else:
                keep_lost.append(t)

        self._tracked = still_tracked
        self._lost = keep_lost
        return [t for t in updated if t.activated]

    # ------------------------------------------------------------------ internos
    def _apply(self, track: Track, obs: Observation, timestamp: float,
               updated: List[Track], still_tracked: List[Track]) -> None:
        track.update(self._kf, obs, timestamp)
        self._maybe_activate(track)
        still_tracked.append(track)
        updated.append(track)

    def _maybe_activate(self, track: Track) -> None:
        if not track.activated and track.hits >= self.cfg.min_hits:
            track.activated = True
            track.local_id = self._next_id
            self._next_id += 1
