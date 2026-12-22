"""
Geometría del EGO CAR: marco de coordenadas y colisión de un punto en movimiento con el vehículo.

Marco (el mismo de adas_geometry.camera_to_ego, vista desde arriba):
    X -> derecha del vehículo,  Y -> frente del vehículo,  origen = centro del EGO CAR.
"""

from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

_EPS = 1e-9


def camera_to_ego(lateral_m: float, forward_m: float, yaw_deg: float) -> Tuple[float, float]:
    """
    Rota un punto del marco de la cámara (lateral, adelante) al marco del EGO CAR (X, Y).
    Misma fórmula que `img_processing.adas_geometry.camera_to_ego`.

    yaw_deg: 0 = cámara al frente, 180 = atrás, 90 = izquierda, -90 = derecha.
    """
    theta = math.radians(yaw_deg)
    ego_x = -forward_m * math.sin(theta) + lateral_m * math.cos(theta)
    ego_y = forward_m * math.cos(theta) + lateral_m * math.sin(theta)
    return ego_x, ego_y


def ego_polar(x: float, y: float) -> Tuple[float, float]:
    """(rango_m, rumbo_deg). Rumbo con la convención de CAMERA_YAWS_DEG: 0 frente, 90 izquierda."""
    return math.hypot(x, y), math.degrees(math.atan2(-x, y))


def heading_deg(vx: float, vy: float) -> float:
    """Dirección del movimiento (0 = hacia el frente, 90 = izquierda, 180 = atrás, -90 = derecha)."""
    if abs(vx) < _EPS and abs(vy) < _EPS:
        return 0.0
    return math.degrees(math.atan2(-vx, vy))


def hfov_deg(focal_px: float, reference_width_px: float) -> float:
    """Campo de visión horizontal de una cámara a partir de la focal calibrada."""
    return 2.0 * math.degrees(math.atan((reference_width_px / 2.0) / focal_px))


def blind_sector_deg(yaws_deg: Dict[int, float], hfov: float) -> float:
    """Grados de la circunferencia que NINGUNA cámara cubre (0 si las cámaras se solapan)."""
    if not yaws_deg:
        return 360.0
    intervals = []
    for yaw in yaws_deg.values():
        lo, hi = yaw - hfov / 2.0, yaw + hfov / 2.0
        # normaliza a [0, 360) partiendo el intervalo si cruza el origen
        lo_n = lo % 360.0
        span = hi - lo
        if lo_n + span > 360.0:
            intervals.append((lo_n, 360.0))
            intervals.append((0.0, lo_n + span - 360.0))
        else:
            intervals.append((lo_n, lo_n + span))
    intervals.sort()
    covered, cur_lo, cur_hi = 0.0, intervals[0][0], intervals[0][1]
    for lo, hi in intervals[1:]:
        if lo <= cur_hi:
            cur_hi = max(cur_hi, hi)
        else:
            covered += cur_hi - cur_lo
            cur_lo, cur_hi = lo, hi
    covered += cur_hi - cur_lo
    return max(0.0, 360.0 - covered)


def corridor_half_extents(ego_width_m: float, ego_length_m: float, margin_m: float) -> Tuple[float, float]:
    """Semiancho (X) y semilargo (Y) del EGO CAR inflado por un margen de seguridad."""
    return ego_width_m / 2.0 + margin_m, ego_length_m / 2.0 + margin_m


def point_box_distance(x: float, y: float, half_w: float, half_l: float) -> float:
    """Distancia de un punto al rectángulo centrado en el origen (0 si está dentro)."""
    dx = max(abs(x) - half_w, 0.0)
    dy = max(abs(y) - half_l, 0.0)
    return math.hypot(dx, dy)


def time_to_box(px: float, py: float, vx: float, vy: float,
                half_w: float, half_l: float) -> Optional[float]:
    """
    Instante t >= 0 en que el punto (px, py) que se mueve a velocidad constante (vx, vy)
    entra al rectángulo centrado en el origen. 0.0 si ya está dentro; None si nunca lo toca.

    Método de las losas (slab) sobre cada eje.
    """
    t_min, t_max = 0.0, float("inf")
    for p, v, half in ((px, vx, half_w), (py, vy, half_l)):
        if abs(v) < _EPS:
            if abs(p) > half:
                return None              # se mueve en paralelo fuera del rectángulo
            continue
        t1, t2 = (-half - p) / v, (half - p) / v
        if t1 > t2:
            t1, t2 = t2, t1
        t_min, t_max = max(t_min, t1), min(t_max, t2)
        if t_min > t_max:
            return None
    if t_max < 0.0:
        return None
    return t_min
