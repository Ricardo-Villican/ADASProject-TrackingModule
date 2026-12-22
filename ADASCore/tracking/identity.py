"""
IDs globales persistentes entre cámaras.

Problema: ByteTrack solo conserva IDs DENTRO de una cámara. Con cámaras que no se solapan
(frontal / trasera / izquierda / derecha), un objeto que sale por un lado de una imagen reaparece
después en otra cámara como un track "nuevo" y el sistema lo contaría dos veces.

Solución: cada track local (cámara, id_local) se enlaza a una IDENTIDAD GLOBAL. Cuando una cámara
confirma un track nuevo, se intenta reasignarle la identidad de un objeto que acaba de
desaparecer de vista (en otra cámara o en la misma), comparando:

    * posición predicha en el marco EGO CAR (cinemática de velocidad constante a partir del
      historial de N fotogramas) contra la posición donde apareció el track nuevo;
    * compatibilidad de clase (misma familia: persona / vehículo / moto / animal / objeto);
    * tiempo fuera de vista (<= max_gap_s). La tolerancia espacial crece con ese tiempo.

Todas las candidatas se resuelven juntas con el algoritmo húngaro, así dos objetos que cruzan a la
vez no se roban el ID. Si ninguna candidata cumple, nace una identidad nueva (preferimos un ID
nuevo antes que un ID robado).

Solape accidental de cámaras: un track nuevo que aparece a menos de `merge_radius_m` de una
identidad que otra cámara ve en ese mismo instante es el MISMO objeto visto por dos cámaras;
se enlaza a la misma identidad en vez de duplicarla.

LIMITACIÓN: el stream solo lleva metadatos (cajas, distancias, polígonos), no píxeles. La
reidentificación es cinemática + clase, sin apariencia. Dos objetos de la misma clase que salen
casi juntos y por la misma zona ciega pueden intercambiar IDs.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Set, Tuple

import numpy as np

from .assignment import linear_assignment
from .byte_tracker import Track, classes_compatible
from .config import TrackingConfig
from .geometry import camera_to_ego, heading_deg
from .models import Observation, TrackedObject
from .motion import (MotionHistory, classify_risk, clamp_speed, closing_speed, estimate_ttc)

_FORBIDDEN = 1e3


@dataclass
class Identity:
    gid: int
    created_t: float
    last_seen_t: float
    last_cam: int
    obs: Observation
    cls_id: int
    label: str
    x: float
    y: float
    motion: MotionHistory
    locals: Dict[int, int] = field(default_factory=dict)       # cámara -> id local activo
    visible_cam: Optional[int] = None    # cámara que lo emparejó en su ÚLTIMO update (None = fuera de vista)
    hits: int = 1
    handoffs: int = 0
    cam_path: List[int] = field(default_factory=list)
    dist_m: float = 0.0                  # última distancia al parachoques FIABLE (caja no recortada)


class GlobalIdentityManager:
    def __init__(self, config: TrackingConfig):
        self.cfg = config
        self._ids: Dict[int, Identity] = {}
        self._local_map: Dict[Tuple[int, int], int] = {}
        self._next_gid = 1
        self._frame_dt: Dict[int, float] = {}
        self._last_update: Dict[int, float] = {}
        self._deferred: Dict[Tuple[int, int], float] = {}   # (cam, id_local) -> primer instante visto sin ID
        self.stats = {"created": 0, "handoffs": 0, "merges": 0, "expired": 0}

    # ------------------------------------------------------------------ utilidades
    @property
    def num_identities(self) -> int:
        return len(self._ids)

    def _yaw(self, cam: int) -> float:
        return self.cfg.camera_yaws_deg.get(cam, 0.0)

    def _min_unseen(self, cam: Optional[int]) -> float:
        """Tiempo que debe pasar sin ver un ID para considerarlo 'fuera de vista' en su cámara."""
        dt = self._frame_dt.get(cam, 0.0) if cam is not None else 0.0
        return max(self.cfg.min_unseen_s, 2.5 * dt)

    def _new_motion(self) -> MotionHistory:
        c = self.cfg
        return MotionHistory(c.history_window, c.min_samples, c.min_span_s, c.history_max_age_s,
                             c.velocity_smoothing, c.max_speed_mps)

    def _predict(self, g: Identity, dt: float) -> Tuple[float, float]:
        """Posición extrapolada en línea recta (velocidad constante)."""
        dt = min(max(dt, 0.0), self.cfg.max_gap_s)
        if not g.motion.has_velocity:
            return g.x, g.y
        return g.x + g.motion.vx * dt, g.y + g.motion.vy * dt

    def _predict_models(self, g: Identity, dt: float) -> List[Tuple[float, float]]:
        """
        Hipótesis de dónde reaparecerá una identidad fuera de vista:
          * línea recta a velocidad constante (objeto que pasa de largo / se acerca), y
          * órbita: conserva su rango al EGO CAR y sigue girando a su velocidad angular
            (objeto que rodea el vehículo; una recta se "pasa de largo" en rango).
        El traspaso usa la que mejor encaje con la posición donde apareció el track nuevo.
        """
        straight = self._predict(g, dt)
        if not g.motion.has_velocity:
            return [straight]
        r = math.hypot(g.x, g.y)
        if r < 0.05:
            return [straight]
        dt = min(max(dt, 0.0), self.cfg.max_gap_s)
        ang_rate = (g.x * g.motion.vy - g.y * g.motion.vx) / (r * r)      # rad/s
        a = math.atan2(g.y, g.x) + ang_rate * dt
        return [straight, (r * math.cos(a), r * math.sin(a))]

    # ------------------------------------------------------------------ actualización
    def update(self, cam: int, now: float, tracks: List[Track], removed_local_ids: List[int]) -> None:
        """Procesa el resultado de ByteTrack de UNA cámara en el instante `now` (reloj del tracker)."""
        prev = self._last_update.get(cam)
        if prev is not None and now > prev:
            dt = now - prev
            old = self._frame_dt.get(cam)
            self._frame_dt[cam] = dt if old is None else 0.8 * old + 0.2 * dt
        self._last_update[cam] = now

        for lid in removed_local_ids:
            self._drop_local(cam, lid)
            self._deferred.pop((cam, lid), None)

        seen: Set[int] = set()
        pending: List[Tuple[Track, float, float]] = []
        for tr in tracks:
            x, y = camera_to_ego(tr.obs.lateral_m, tr.obs.dist_m, self._yaw(cam))
            gid = self._local_map.get((cam, tr.local_id))
            g = self._ids.get(gid) if gid is not None else None
            if g is None:
                self._local_map.pop((cam, tr.local_id), None)
                # Un track nuevo con la caja recortada por el borde (objeto entrando a la imagen) tiene
                # una distancia errónea: se espera a una observación fiable antes de darle ID, para que
                # el traspaso entre cámaras compare posiciones reales.
                key = (cam, tr.local_id)
                first = self._deferred.setdefault(key, now)
                if tr.obs.truncated and now - first < self.cfg.truncation_grace_s:
                    continue
                self._deferred.pop(key, None)
                pending.append((tr, x, y))
            else:
                self._observe(g, cam, tr, now, x, y)
                seen.add(g.gid)

        # Lo que esta cámara veía y ya no empareja queda "fuera de vista" ANTES de resolver los
        # tracks nuevos: así un track que ByteTrack fragmentó puede recuperar su propio ID.
        for g in self._ids.values():
            if g.visible_cam == cam and g.gid not in seen:
                g.visible_cam = None

        if pending:
            self._resolve_new(cam, now, pending, seen)

        self._expire(now)

    def _drop_local(self, cam: int, local_id: int) -> None:
        gid = self._local_map.pop((cam, local_id), None)
        g = self._ids.get(gid) if gid is not None else None
        if g is not None and g.locals.get(cam) == local_id:
            del g.locals[cam]

    def _observe(self, g: Identity, cam: int, tr: Track, now: float, x: float, y: float) -> None:
        reliable = not tr.obs.truncated
        if not reliable:
            # Caja recortada: la posición medida no es fiable. Se extrapola con la velocidad ya
            # conocida y la muestra NO entra al historial de movimiento.
            x, y = self._predict(g, now - g.last_seen_t)
        if g.last_cam != cam and (not g.cam_path or g.cam_path[-1] != cam):
            g.cam_path.append(cam)
        g.last_cam = cam
        g.last_seen_t = max(g.last_seen_t, now)
        g.visible_cam = cam
        g.obs = tr.obs
        g.cls_id = tr.cls_id
        g.label = tr.label
        g.x, g.y = x, y
        g.locals[cam] = tr.local_id
        g.hits += 1
        if reliable:
            g.dist_m = tr.obs.dist_m
            g.motion.add(now, x, y)

    def _attach(self, g: Identity, cam: int, tr: Track, now: float, x: float, y: float,
                handoff: bool) -> None:
        old = g.locals.get(cam)
        if old is not None and old != tr.local_id:
            self._local_map.pop((cam, old), None)     # el local anterior (perdido) cede el ID
        self._local_map[(cam, tr.local_id)] = g.gid
        if handoff and g.last_cam != cam:
            g.handoffs += 1
            self.stats["handoffs"] += 1
        self._observe(g, cam, tr, now, x, y)

    def _resolve_new(self, cam: int, now: float, pending, seen: Set[int]) -> None:
        cfg = self.cfg
        cands: List[Tuple[Identity, bool]] = []       # (identidad, es_solape)
        for g in self._ids.values():
            if g.gid in seen:
                continue
            age = max(now - g.last_seen_t, 0.0)
            if age > cfg.max_gap_s:
                continue
            if g.visible_cam is None:
                cands.append((g, False))               # fuera de vista: candidata de traspaso
            elif g.visible_cam != cam:
                if age >= self._min_unseen(g.visible_cam):
                    cands.append((g, False))           # su cámara lleva rato sin verlo
                elif cfg.merge_radius_m > 0:
                    cands.append((g, True))            # visto por otra cámara AHORA: posible solape

        assigned: Dict[int, Tuple[Identity, bool]] = {}
        if cands:
            cost = np.full((len(pending), len(cands)), _FORBIDDEN)
            for i, (tr, x, y) in enumerate(pending):
                for j, (g, overlap) in enumerate(cands):
                    if not classes_compatible(tr.cls_id, g.cls_id):
                        continue
                    age = max(now - g.last_seen_t, 0.0)
                    if overlap:
                        models, radius = [(g.x, g.y)], cfg.merge_radius_m
                    else:
                        models = self._predict_models(g, age)
                        radius = cfg.handoff_radius_m + cfg.handoff_growth_mps * age
                    d = min(math.hypot(x - px, y - py) for px, py in models)
                    if d <= radius:
                        cost[i, j] = d / radius
            matches, _, _ = linear_assignment(cost, 1.0)
            for i, j in matches:
                assigned[i] = cands[j]

        for i, (tr, x, y) in enumerate(pending):
            if i in assigned:
                g, overlap = assigned[i]
                if overlap:
                    self.stats["merges"] += 1
                self._attach(g, cam, tr, now, x, y, handoff=not overlap)
                seen.add(g.gid)
            else:
                self._create(cam, now, tr, x, y)

    def _create(self, cam: int, now: float, tr: Track, x: float, y: float) -> Identity:
        g = Identity(gid=self._next_gid, created_t=now, last_seen_t=now, last_cam=cam, obs=tr.obs,
                     cls_id=tr.cls_id, label=tr.label, x=x, y=y, motion=self._new_motion(),
                     cam_path=[cam], dist_m=tr.obs.dist_m)
        self._next_gid += 1
        self.stats["created"] += 1
        self._ids[g.gid] = g
        self._local_map[(cam, tr.local_id)] = g.gid
        g.locals[cam] = tr.local_id
        g.visible_cam = cam
        g.motion.add(now, x, y)
        return g

    def _expire(self, now: float) -> None:
        dead = [g for g in self._ids.values()
                if g.visible_cam is None and now - g.last_seen_t > self.cfg.max_gap_s]
        for g in dead:
            for cam, lid in list(g.locals.items()):
                self._local_map.pop((cam, lid), None)
            del self._ids[g.gid]
            self.stats["expired"] += 1

    # ------------------------------------------------------------------ escena publicable
    def snapshot(self, now: float) -> List[TrackedObject]:
        """Todas las identidades vivas (VISIBLE y PREDICTED) en el instante `now`, de más a menos peligrosa."""
        cfg = self.cfg
        out: List[TrackedObject] = []
        for g in self._ids.values():
            unseen = max(now - g.last_seen_t, 0.0)
            visible = g.visible_cam is not None and unseen <= cfg.visible_timeout_s
            if not visible and unseen > cfg.predict_report_s:
                continue
            x, y = (g.x, g.y) if visible else self._predict(g, unseen)

            if g.motion.has_velocity:
                vx, vy = clamp_speed(g.motion.vx, g.motion.vy, cfg.max_speed_mps)
                ttc = estimate_ttc(x, y, vx, vy, cfg.ego_width_m, cfg.ego_length_m,
                                   cfg.ttc_margin_m, cfg.ttc_horizon_s)
                closing = closing_speed(x, y, vx, vy)
            else:
                vx = vy = closing = 0.0
                ttc = None

            o = g.obs
            box = (int(o.x1), int(o.y1), int(o.x2), int(o.y2)) if visible else (0, 0, 0, 0)
            out.append(TrackedObject(
                track_id=g.gid, camera_id=g.last_cam,
                local_track_id=g.locals.get(g.last_cam, 0) if visible else 0,
                cls_id=g.cls_id, label=g.label, conf=o.conf, visible=visible, box=box,
                x=x, y=y, dist_m=g.dist_m, vx=vx, vy=vy,
                speed_mps=math.hypot(vx, vy), heading_deg=heading_deg(vx, vy),
                closing_speed_mps=closing, ttc_s=ttc,
                risk=classify_risk(ttc, cfg.ttc_warning_s, cfg.ttc_critical_s),
                history_samples=len(g.motion), age_s=max(now - g.created_t, 0.0),
                seconds_since_seen=0.0 if visible else unseen,
                camera_handoffs=g.handoffs, camera_path=tuple(g.cam_path),
            ))
        out.sort(key=lambda t: t.sort_key)
        return out
