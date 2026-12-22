"""
Publisher / subscriber eCAL para el esquema `TrackedObjects` (protos/TrackedObjects.proto).

`interfaces/ecal_interface.py` está atado a `VideoFrame`, así que el tracker tiene su propia
interfaz, con la misma estructura. No toca ni reemplaza la original.

Nota sobre eCAL: `ecal_core.initialize()` es global al proceso. A diferencia de la interfaz de
video, `close()` aquí NO llama a `finalize()`: lo hace `finalize()` (una vez, al terminar el
proceso), para no cerrar eCAL bajo los demás publicadores/suscriptores del mismo nodo.
"""

from typing import Callable

import ecal.core.core as ecal_core
from ecal.core.publisher import ProtoPublisher
from ecal.core.subscriber import ProtoSubscriber

from protos import TrackedObjects_pb2

DEFAULT_TOPIC = "adas_tracked_objects"


def _initialize(component_name: str) -> None:
    try:
        ecal_core.initialize(component_name)
    except TypeError:
        ecal_core.initialize([], component_name)


def finalize() -> None:
    """Cierra eCAL una sola vez, al final del proceso."""
    if hasattr(ecal_core, "initialized") and ecal_core.initialized():
        ecal_core.finalize()


def patch_ecal_bytes_compat() -> None:
    """
    Compatibilidad bytearray -> bytes para ProtoSubscriber. Misma corrección que aplica
    `AIStreamManagerSub` (comparten la marca `_adas_patched`, así que nunca se parchea dos veces).
    """
    if not hasattr(ProtoSubscriber, "_on_receive") or getattr(ProtoSubscriber, "_adas_patched", False):
        return
    original = ProtoSubscriber._on_receive

    def patched(self, topic_name, msg, time_stamp):
        if isinstance(msg, (bytearray, memoryview)):
            msg = bytes(msg)
        return original(self, topic_name, msg, time_stamp)

    ProtoSubscriber._on_receive = patched
    ProtoSubscriber._adas_patched = True


class EcalTracksPublisher:
    """Publica mensajes `adas.tracking.TrackedObjects`."""

    def __init__(self, topic_name: str = DEFAULT_TOPIC, component_name: str = "ADAS-Tracker"):
        _initialize(component_name)
        self.pub = ProtoPublisher(topic_name, TrackedObjects_pb2.TrackedObjects)
        self.topic_name = topic_name
        self.sent_count = 0
        self.total_bytes = 0

    def send(self, msg) -> dict:
        self.pub.send(msg)
        size = msg.ByteSize()
        self.sent_count += 1
        self.total_bytes += size
        return {"size": size, "total_sent": self.sent_count, "total_bytes": self.total_bytes}

    def close(self) -> None:
        print(f"📊 Tracker: {self.sent_count} mensajes TrackedObjects enviados "
              f"({self.total_bytes / 1024:.1f} KB)")


class EcalTracksSubscriber:
    """Recibe `adas.tracking.TrackedObjects`. El callback corre en un hilo de eCAL."""

    def __init__(self, topic_name: str, callback: Callable, component_name: str = "ADAS-Tracks-Listener"):
        _initialize(component_name)
        patch_ecal_bytes_compat()
        self.sub = ProtoSubscriber(topic_name, TrackedObjects_pb2.TrackedObjects)
        self.topic_name = topic_name
        self.received_count = 0
        self.running = True
        self._callback = callback
        self.sub.set_callback(self._on_message)

    def _on_message(self, topic_name, msg, time_stamp):
        if not self.running:
            return
        try:
            self.received_count += 1
            self._callback(topic_name, msg, time_stamp)
        except Exception as e:                     # noqa: BLE001 - nunca tumbar el hilo de eCAL
            print(f"❌ Error en callback de tracks: {e}")

    def close(self) -> None:
        self.running = False


def create_tracks_publisher(topic_name: str = DEFAULT_TOPIC, component_name: str = "ADAS-Tracker"):
    """
    Publisher del middleware configurado en utils.connection_conf.MIDDLEWARE_TYPE.

    eCAL es el camino probado. Con "rabbitmq" se reutiliza el publisher genérico del proyecto
    (serializa cualquier Protobuf con SerializeToString); NO está probado con este esquema.
    """
    try:
        from utils.connection_conf import MIDDLEWARE_TYPE
    except ImportError:
        MIDDLEWARE_TYPE = "ecal"
    if MIDDLEWARE_TYPE == "rabbitmq":
        from interfaces.rabbitmq_interface import create_publisher
        return create_publisher(topic_name, component_name)
    return EcalTracksPublisher(topic_name, component_name)
