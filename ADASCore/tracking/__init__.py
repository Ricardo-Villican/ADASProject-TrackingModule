"""
Módulo de tracking del ADAS: IDs persistentes (ByteTrack / SORT), IDs globales entre cámaras,
vectores de movimiento sobre N fotogramas y Time-To-Collision.

Núcleo puro (numpy): no importa eCAL ni el resto del proyecto, por lo que se puede probar solo.
"""

from .byte_tracker import ByteTracker, Track
from .config import TrackingConfig
from .models import Observation, TrackedObject
from .multi_tracker import MultiCameraTracker

__all__ = ["ByteTracker", "Track", "TrackingConfig", "Observation", "TrackedObject",
           "MultiCameraTracker"]
