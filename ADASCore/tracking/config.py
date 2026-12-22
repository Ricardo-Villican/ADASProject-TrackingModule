"""
Parámetros del módulo de tracking.

Todos los valores por defecto están pensados para el vehículo a ESCALA del proyecto
(EGO CAR de 0.25 x 0.45 m, objetos a 0.3-3 m) y deben afinarse con grabaciones reales:
no hay calibración de movimiento en el repositorio, solo de distancia (FOCAL_LENGTH).
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from typing import Dict

# Orientación de cada cámara respecto al EGO CAR (mismos valores que
# utils.pub_sub_conf.CAMERA_YAWS_DEG: 0 = frente, 180 = atrás, 90 = izquierda, -90 = derecha).
DEFAULT_CAMERA_YAWS_DEG: Dict[int, float] = {1: 0.0, 2: 180.0, 3: 90.0, 4: -90.0}

ALGORITHMS = ("bytetrack", "sort")


def _project_value(name: str, default):
    """Lee un valor de utils.pub_sub_conf si el módulo del proyecto está disponible."""
    try:
        from utils import pub_sub_conf          # type: ignore
        return getattr(pub_sub_conf, name, default)
    except Exception:                            # noqa: BLE001 - módulo ausente o con otra forma
        return default


def default_camera_yaws() -> Dict[int, float]:
    return dict(_project_value("CAMERA_YAWS_DEG", DEFAULT_CAMERA_YAWS_DEG))


@dataclass
class TrackingConfig:
    # ------------------------------------------------------------ ByteTrack / SORT (por cámara)
    algorithm: str = "bytetrack"          # "bytetrack" (2 pasadas, usa cajas de baja confianza) | "sort"
    track_high_thresh: float = 0.50       # conf >= esto: detección "alta"
    track_low_thresh: float = 0.10        # conf < esto: se ignora. Entre low y high: 2.ª pasada
    new_track_thresh: float = 0.50        # conf mínima para INICIAR un track
    match_thresh: float = 0.80            # coste máx (1 - IoU) en la 1.ª asociación
    low_match_thresh: float = 0.50        # coste máx en la 2.ª asociación (cajas de baja conf.)
    unconfirmed_match_thresh: float = 0.70
    min_hits: int = 2                     # detecciones para confirmar un track (1 = inmediato)
    lost_buffer_s: float = 1.0            # un track no visto se conserva este tiempo antes de borrarse

    # ------------------------------------------------------------ movimiento / TTC
    history_window: int = 10              # N fotogramas usados para el vector de movimiento
    history_max_age_s: float = 2.0        # muestras más viejas se descartan aunque haya hueco en N
    min_samples: int = 3                  # mínimo de muestras para estimar velocidad
    min_span_s: float = 0.12              # tiempo mínimo cubierto por las muestras
    velocity_smoothing: float = 0.6       # EMA: peso de la estimación nueva (1 = sin suavizado)
    max_speed_mps: float = 5.0            # recorte de velocidades absurdas
    ego_width_m: float = field(default_factory=lambda: _project_value("ADAS_EGO_WIDTH_M", 0.25))
    ego_length_m: float = field(default_factory=lambda: _project_value("ADAS_EGO_LENGTH_M", 0.45))
    ttc_margin_m: float = 0.10            # el EGO CAR se infla este margen a cada lado
    ttc_horizon_s: float = 10.0           # TTC mayores a esto se reportan como "sin colisión"
    ttc_warning_s: float = 3.0            # TTC < esto  -> COLLISION_RISK_WARNING
    ttc_critical_s: float = 1.5           # TTC < esto  -> COLLISION_RISK_CRITICAL

    # ------------------------------------------------------------ ID global entre cámaras
    max_gap_s: float = 4.0                # tiempo máx. fuera de vista para poder recuperar el ID
    min_unseen_s: float = 0.08            # un ID visible "reciente" no se puede reasignar antes de esto
    handoff_radius_m: float = 0.35        # tolerancia espacial base del traspaso
    handoff_growth_mps: float = 0.40      # cuánto crece la tolerancia por segundo fuera de vista
    merge_radius_m: float = 0.25          # duplicado por solape de cámaras (0 = desactivado)
    predict_report_s: float = 1.5         # cuánto se publican los IDs PREDICTED (fuera de vista)
    visible_timeout_s: float = 0.5        # sin frames de su cámara por este tiempo -> deja de ser VISIBLE
    edge_margin_px: int = 3               # una caja a <= este margen del borde del frame está recortada
    truncation_grace_s: float = 2.5       # un track nuevo recortado espera una observación fiable este tiempo (objetos anchos tardan más en entrar completos)

    # ------------------------------------------------------------ nodo
    dedupe_identical_frames: bool = True  # ignora resultados de IA repetidos (misma inferencia, otro frame)
    dedupe_refresh_s: float = 0.4         # un resultado idéntico se acepta igual si pasó este tiempo (objeto quieto)
    camera_yaws_deg: Dict[int, float] = field(default_factory=default_camera_yaws)

    def __post_init__(self):
        if self.algorithm not in ALGORITHMS:
            raise ValueError(f"algorithm '{self.algorithm}' no válido. Usa uno de {ALGORITHMS}")
        if self.history_window < 2:
            raise ValueError("history_window debe ser >= 2")
        if self.min_samples < 2:
            raise ValueError("min_samples debe ser >= 2")
        if not 0.0 < self.velocity_smoothing <= 1.0:
            raise ValueError("velocity_smoothing debe estar en (0, 1]")
        if self.ttc_critical_s > self.ttc_warning_s:
            raise ValueError("ttc_critical_s no puede ser mayor que ttc_warning_s")

    @classmethod
    def from_overrides(cls, **overrides) -> "TrackingConfig":
        """Crea la config ignorando las claves None (útil con argparse)."""
        valid = {f.name for f in fields(cls)}
        clean = {k: v for k, v in overrides.items() if k in valid and v is not None}
        return cls(**clean)
