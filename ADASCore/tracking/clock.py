"""
Alineación de relojes entre nodos.

Cada VideoFrame trae `timestamp` del reloj del nodo emisor (cámara Edge o relay), y esos
relojes no están sincronizados entre sí. Para seguir un objeto que pasa de una cámara a otra
(y para medir cuánto estuvo fuera de vista) hace falta un eje de tiempo común: el del nodo tracker.

Método: por cada stream se guarda el mínimo reciente de (t_recepción - t_emisor). Ese mínimo es
el desfase de relojes más el retardo de red más pequeño visto, así que
    t_alineado = t_emisor + mínimo
elimina el jitter de red y nunca queda en el futuro respecto al reloj local.
"""

from __future__ import annotations

from collections import deque
from typing import Deque, Dict


class ClockAligner:
    def __init__(self, window: int = 200):
        self._window = window
        self._offsets: Dict[int, Deque[float]] = {}
        self._last: Dict[int, float] = {}

    def align(self, stream_id: int, source_ts: float, rx_time: float) -> float:
        """Devuelve el instante del frame en el reloj del tracker (monótono por stream)."""
        if not source_ts or source_ts <= 0.0:                 # mensaje sin timestamp válido
            aligned = rx_time
        else:
            offsets = self._offsets.setdefault(stream_id, deque(maxlen=self._window))
            offsets.append(rx_time - source_ts)
            aligned = source_ts + min(offsets)
        aligned = max(aligned, self._last.get(stream_id, float("-inf")))
        self._last[stream_id] = aligned
        return aligned
