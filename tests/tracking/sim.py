"""
Simulador para las pruebas: genera detecciones como las produciría una cámara real.

Usa el MISMO modelo geométrico que `img_processing.adas_geometry.build_detection`
(focal 700 px calibrada a 640 px, offset de parachoques 0.05 m, ancho real por clase) pero
en sentido inverso: dado un punto en el marco EGO CAR devuelve la caja que vería la cámara.
"""

import math
import random
from typing import Dict, Optional

from tracking.models import Observation

FOCAL = 700.0
REF_WIDTH = 640
FRAME_W, FRAME_H = 640, 480
BUMPER = 0.05
YAWS = {1: 0.0, 2: 180.0, 3: 90.0, 4: -90.0}
REAL_WIDTH = {0: 0.45, 2: 1.80, 3: 0.80, 5: 2.50, 7: 2.50}
LABELS = {0: "Peaton", 2: "Auto", 3: "Moto", 5: "Autobus", 7: "Camion"}
ASPECT = {0: 2.2, 2: 0.8, 3: 1.3, 5: 1.0, 7: 1.0}      # alto / ancho de la caja


def ego_to_camera(x: float, y: float, yaw_deg: float):
    """Inversa de camera_to_ego: (lateral, adelante) en el marco de la cámara."""
    th = math.radians(yaw_deg)
    lateral = x * math.cos(th) + y * math.sin(th)
    forward = -x * math.sin(th) + y * math.cos(th)
    return lateral, forward


def project(x: float, y: float, cam: int, cls_id: int = 0, conf: float = 0.8,
            noise_px: float = 0.0, rng: Optional[random.Random] = None,
            yaws: Optional[Dict[int, float]] = None) -> Optional[Observation]:
    """Observation de un objeto en (x, y) visto por la cámara `cam`, o None si queda fuera del FOV."""
    yaw = (yaws or YAWS)[cam]
    lateral, forward = ego_to_camera(x, y, yaw)
    z = forward - BUMPER
    if z <= 0.05:
        return None
    real_w = REAL_WIDTH[cls_id]
    width_px = real_w * FOCAL / z
    cx = FRAME_W / 2.0 + lateral * FOCAL / z
    if rng is not None and noise_px:
        width_px += rng.gauss(0, noise_px)
        cx += rng.gauss(0, noise_px)
    width_px = max(width_px, 2.0)
    height_px = width_px * ASPECT[cls_id]
    x1, x2 = cx - width_px / 2.0, cx + width_px / 2.0
    # el objeto debe verse (aunque sea parcialmente) dentro del frame
    if x2 < 0 or x1 > FRAME_W:
        return None
    cy = FRAME_H * 0.6
    y1, y2 = cy - height_px / 2.0, cy + height_px / 2.0
    # lo que reporta el detector son las coordenadas ya recortadas al frame
    x1c, x2c = max(x1, 0.0), min(x2, FRAME_W - 1.0)
    if x2c - x1c < 4:
        return None
    # distancias calculadas igual que build_detection (a partir de la caja)
    z_m = max(real_w * FOCAL / (x2c - x1c), 0.05) if (x1c, x2c) != (x1, x2) else z
    lateral_m = (((x1c + x2c) / 2.0 - FRAME_W / 2.0) * z_m) / FOCAL
    return Observation(x1=x1c, y1=y1, x2=x2c, y2=y2, cls_id=cls_id, label=LABELS[cls_id],
                       conf=conf, z_m=z_m, lateral_m=lateral_m, dist_m=z_m + BUMPER,
                       real_width_m=real_w)


def visible_cameras(x: float, y: float, cls_id: int = 0):
    return [c for c in YAWS if project(x, y, c, cls_id) is not None]


# ----------------------------------------------------------------------------------------------
# Runner de escenas multi-cámara
# ----------------------------------------------------------------------------------------------
class Result:
    def __init__(self, tracker, log, scenes):
        self.tracker = tracker
        self.log = log              # {idx_objeto: [(t, cam, track_id)]} solo cuando el ID está VISIBLE y cerca
        self.scenes = scenes        # [(t, escena)] después de cada ronda de cámaras

    def ids(self, i):
        return sorted({g for _, _, g in self.log[i]})

    def cams(self, i):
        out = []
        for _, c, _ in self.log[i]:
            if not out or out[-1] != c:
                out.append(c)
        return out

    @property
    def stats(self):
        return self.tracker.stats


def simulate(trajectories, seconds=8.0, fps=30, config=None, yaws=None, frame_width=FRAME_W,
             noise_px=0.0, seed=1, match_radius=0.6):
    """
    trajectories: lista de (clase, f) con f(t) -> (x, y) en el marco EGO CAR, o None si el objeto
    no existe en ese instante. Cada ronda actualiza las cámaras en orden con 1 ms de desfase.
    """
    from tracking import MultiCameraTracker, TrackingConfig
    cfg = config or TrackingConfig(**({'camera_yaws_deg': dict(yaws)} if yaws else {}))
    cams = sorted((yaws or YAWS))
    rng = random.Random(seed)
    tracker = MultiCameraTracker(cfg)
    dt = 1.0 / fps
    log = {i: [] for i in range(len(trajectories))}
    scenes = []
    for k in range(int(seconds * fps)):
        t = k * dt
        positions = {}
        for i, (cls, f) in enumerate(trajectories):
            p = f(t)
            if p is not None:
                positions[i] = p
        scene = []
        for c in cams:
            obs = []
            for i, (x, y) in positions.items():
                o = project(x, y, c, trajectories[i][0], noise_px=noise_px, rng=rng, yaws=yaws)
                if o is not None:
                    obs.append(o)
            scene = tracker.update(c, obs, t + c * 0.001, frame_width=frame_width)
        scenes.append((t, scene))
        for i, (x, y) in positions.items():
            vis = [s for s in scene if s.visible and math.hypot(s.x - x, s.y - y) < match_radius]
            if vis:
                best = min(vis, key=lambda s: math.hypot(s.x - x, s.y - y))
                log[i].append((round(t, 3), best.camera_id, best.track_id))
    return Result(tracker, log, scenes)


def orbit(r, phi0_deg, omega_deg_s):
    """Trayectoria circular alrededor del EGO CAR. phi: 0 = frente, + hacia la derecha."""
    def f(t):
        phi = math.radians(phi0_deg + omega_deg_s * t)
        return r * math.sin(phi), r * math.cos(phi)
    return f


def line(x0, y0, vx, vy, t_on=0.0, t_off=float("inf")):
    def f(t):
        if t < t_on or t > t_off:
            return None
        return x0 + vx * (t - t_on), y0 + vy * (t - t_on)
    return f
