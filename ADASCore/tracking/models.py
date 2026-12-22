"""Tipos de datos del módulo de tracking (sin dependencias de eCAL ni del resto del proyecto)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class Observation:
    """
    Una detección lista para seguir. Se construye desde `adas_geometry.Detection`
    (lo que devuelve `AsyncADASDetector.get()`) o desde un `DetectedObject` del Protobuf:
    ambos exponen los mismos atributos, por eso `from_detection` usa duck-typing.
    """
    x1: float
    y1: float
    x2: float
    y2: float
    cls_id: int
    label: str
    conf: float
    z_m: float            # distancia sobre el eje óptico
    lateral_m: float      # desplazamiento lateral (+ = derecha de la imagen)
    dist_m: float         # distancia al parachoques (z_m + offset)
    real_width_m: float = 0.0
    # La caja toca el borde del frame: el objeto está cortado y `build_detection` calcula la
    # distancia con el ANCHO RECORTADO, así que z_m / lateral_m / dist_m no son fiables.
    truncated: bool = False

    @classmethod
    def from_detection(cls, det) -> "Observation":
        return cls(
            x1=float(det.x1), y1=float(det.y1), x2=float(det.x2), y2=float(det.y2),
            cls_id=int(det.cls_id), label=str(det.label), conf=float(det.conf),
            z_m=float(det.z_m), lateral_m=float(det.lateral_m), dist_m=float(det.dist_m),
            real_width_m=float(getattr(det, "real_width_m", 0.0)),
        )

    @property
    def tlbr(self) -> Tuple[float, float, float, float]:
        return (self.x1, self.y1, self.x2, self.y2)

    @property
    def valid(self) -> bool:
        return self.x2 > self.x1 and self.y2 > self.y1


@dataclass(frozen=True)
class TrackedObject:
    """Estado publicable de un ID global en un instante (espejo de `TrackedObject` en el .proto)."""
    track_id: int
    camera_id: int
    local_track_id: int           # 0 si está fuera de vista
    cls_id: int
    label: str
    conf: float
    visible: bool                 # True = VISIBLE, False = PREDICTED
    box: Tuple[int, int, int, int]
    x: float                      # posición en el marco EGO CAR (X derecha, Y frente)
    y: float
    dist_m: float
    vx: float
    vy: float
    speed_mps: float
    heading_deg: float
    closing_speed_mps: float
    ttc_s: Optional[float]        # None = sin colisión prevista o datos insuficientes
    risk: int                     # 0 none, 1 warning, 2 critical
    history_samples: int
    age_s: float
    seconds_since_seen: float
    camera_handoffs: int
    camera_path: Tuple[int, ...]

    @property
    def sort_key(self):
        """Más peligroso primero: riesgo desc, luego TTC asc, luego distancia asc."""
        return (-self.risk, self.ttc_s if self.ttc_s is not None else float("inf"), self.dist_m)
