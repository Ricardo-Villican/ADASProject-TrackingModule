"""
Vectores de movimiento (ventana de N fotogramas) y Time-To-Collision.

Velocidad
    Regresión lineal ponderada de la posición (x, y) en el marco EGO CAR contra el tiempo,
    sobre las últimas N muestras. Las muestras recientes pesan más. Es la velocidad RELATIVA al
    EGO CAR (si el auto se mueve, incluye su movimiento): justo lo que importa para colisionar.

TTC
    Supone velocidad relativa constante y calcula cuándo el punto entra al rectángulo del EGO CAR
    inflado por un margen (método de las losas). A diferencia de "distancia / velocidad de
    acercamiento", esto descarta objetos que se acercan pero pasan de largo por un costado.
    La estimación no depende del ancho real asumido por clase: solo de la geometría relativa.
"""

from __future__ import annotations

import math
from collections import deque
from typing import Deque, Optional, Sequence, Tuple

import numpy as np

from .geometry import corridor_half_extents, time_to_box

Sample = Tuple[float, float, float]          # (t, x, y)

RISK_NONE, RISK_WARNING, RISK_CRITICAL = 0, 1, 2


def fit_velocity(samples: Sequence[Sample], min_samples: int = 3, min_span_s: float = 0.12,
                 max_age_s: float = 2.0) -> Optional[Tuple[float, float]]:
    """
    Velocidad (vx, vy) en m/s por regresión ponderada. None si no hay datos suficientes.

    Solo se usan muestras no más viejas que `max_age_s` respecto a la más reciente.
    """
    if len(samples) < min_samples:
        return None
    t_last = samples[-1][0]
    window = [s for s in samples if t_last - s[0] <= max_age_s]
    if len(window) < min_samples:
        return None

    arr = np.asarray(window, dtype=np.float64)
    t, x, y = arr[:, 0], arr[:, 1], arr[:, 2]
    span = float(t[-1] - t[0])
    if span < min_span_s:
        return None

    # Pesos: la muestra más reciente pesa 1, la más vieja 0.25 (decaimiento exponencial en el tiempo).
    w = np.exp(np.log(0.25) * (t[-1] - t) / span)
    sw = w.sum()
    t_mean = float((w * t).sum() / sw)
    dt = t - t_mean
    denom = float((w * dt * dt).sum())
    if denom < 1e-12:
        return None
    vx = float((w * dt * (x - (w * x).sum() / sw)).sum() / denom)
    vy = float((w * dt * (y - (w * y).sum() / sw)).sum() / denom)
    return vx, vy


def clamp_speed(vx: float, vy: float, max_speed: float) -> Tuple[float, float]:
    speed = math.hypot(vx, vy)
    if speed > max_speed > 0:
        k = max_speed / speed
        return vx * k, vy * k
    return vx, vy


def closing_speed(x: float, y: float, vx: float, vy: float) -> float:
    """Componente radial de la velocidad: > 0 el objeto se acerca al centro del EGO CAR."""
    r = math.hypot(x, y)
    if r < 1e-9:
        return 0.0
    return -(x * vx + y * vy) / r


def estimate_ttc(x: float, y: float, vx: float, vy: float, ego_width_m: float, ego_length_m: float,
                 margin_m: float, horizon_s: float) -> Optional[float]:
    """TTC en segundos, o None si no hay colisión prevista dentro del horizonte."""
    half_w, half_l = corridor_half_extents(ego_width_m, ego_length_m, margin_m)
    ttc = time_to_box(x, y, vx, vy, half_w, half_l)
    if ttc is None or ttc > horizon_s:
        return None
    return ttc


def classify_risk(ttc_s: Optional[float], warning_s: float, critical_s: float) -> int:
    if ttc_s is None:
        return RISK_NONE
    if ttc_s < critical_s:
        return RISK_CRITICAL
    if ttc_s < warning_s:
        return RISK_WARNING
    return RISK_NONE


class MotionHistory:
    """Últimas N posiciones (t, x, y) de un ID global y su velocidad suavizada."""

    def __init__(self, window: int, min_samples: int, min_span_s: float, max_age_s: float,
                 smoothing: float, max_speed: float):
        self._samples: Deque[Sample] = deque(maxlen=window)
        self._min_samples = min_samples
        self._min_span_s = min_span_s
        self._max_age_s = max_age_s
        self._alpha = smoothing
        self._max_speed = max_speed
        self.vx = 0.0
        self.vy = 0.0
        self.has_velocity = False

    def __len__(self) -> int:
        return len(self._samples)

    def add(self, t: float, x: float, y: float) -> None:
        # Evita muestras con el mismo instante (dos cámaras alineadas al mismo reloj).
        if self._samples and t <= self._samples[-1][0]:
            if t == self._samples[-1][0]:
                self._samples[-1] = (t, x, y)
            return
        self._samples.append((t, x, y))
        est = fit_velocity(self._samples, self._min_samples, self._min_span_s, self._max_age_s)
        if est is None:
            return
        vx, vy = clamp_speed(est[0], est[1], self._max_speed)
        if self.has_velocity:
            a = self._alpha
            self.vx = a * vx + (1.0 - a) * self.vx
            self.vy = a * vy + (1.0 - a) * self.vy
        else:
            self.vx, self.vy = vx, vy
            self.has_velocity = True
