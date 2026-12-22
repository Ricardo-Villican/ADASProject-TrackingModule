"""
Filtro de Kalman de velocidad constante para cajas (el de SORT / ByteTrack / DeepSORT).

Estado:       [cx, cy, a, h, vcx, vcy, va, vh]   (a = ancho / alto)
Medición:     [cx, cy, a, h]
Un paso = una actualización del tracker (dt = 1), igual que en la implementación de referencia.
Las velocidades en m/s NO salen de aquí sino de `motion.MotionHistory` (posiciones métricas).
"""

from __future__ import annotations

from typing import Tuple

import numpy as np

_STD_POS = 1.0 / 20
_STD_VEL = 1.0 / 160


def tlbr_to_xyah(tlbr) -> np.ndarray:
    x1, y1, x2, y2 = (float(v) for v in tlbr)
    w, h = x2 - x1, y2 - y1
    return np.array([x1 + w / 2.0, y1 + h / 2.0, w / max(h, 1e-6), h], dtype=np.float64)


def xyah_to_tlbr(xyah: np.ndarray) -> np.ndarray:
    cx, cy, a, h = xyah[:4]
    w = a * h
    return np.array([cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0], dtype=np.float64)


class KalmanBoxFilter:
    def __init__(self):
        self._motion = np.eye(8)
        for i in range(4):
            self._motion[i, 4 + i] = 1.0
        self._update = np.eye(4, 8)

    def initiate(self, measurement: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        mean = np.r_[measurement, np.zeros(4)]
        h = measurement[3]
        std = [2 * _STD_POS * h, 2 * _STD_POS * h, 1e-2, 2 * _STD_POS * h,
               10 * _STD_VEL * h, 10 * _STD_VEL * h, 1e-5, 10 * _STD_VEL * h]
        return mean, np.diag(np.square(std))

    def predict(self, mean: np.ndarray, cov: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        h = mean[3]
        std = [_STD_POS * h, _STD_POS * h, 1e-2, _STD_POS * h,
               _STD_VEL * h, _STD_VEL * h, 1e-5, _STD_VEL * h]
        mean = self._motion @ mean
        cov = self._motion @ cov @ self._motion.T + np.diag(np.square(std))
        return mean, cov

    def update(self, mean: np.ndarray, cov: np.ndarray, measurement: np.ndarray):
        h = mean[3]
        std = [_STD_POS * h, _STD_POS * h, 1e-1, _STD_POS * h]
        innovation_cov = self._update @ cov @ self._update.T + np.diag(np.square(std))
        gain = np.linalg.solve(innovation_cov, (cov @ self._update.T).T).T
        mean = mean + gain @ (measurement - self._update @ mean)
        cov = cov - gain @ innovation_cov @ gain.T
        return mean, cov
