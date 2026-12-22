# ADASProject-TrackingModule

Módulo de **tracking** para la red ADAS (eCAL + YOLO). Se agrega como un nodo nuevo,
`main_tracker.py`, que **no modifica ningún nodo existente** (cámaras, relay, central): lee los
streams de detecciones que ya se publican y emite un topic nuevo con IDs persistentes, vectores de
movimiento y Time-To-Collision (TTC).

```
 Edge cam 1..4 ──► webcam_stream_N (VideoFrame.objects) ──►  main_tracker.py  ──► adas_tracked_objects
 (AsyncADASDetector)        o el relay del Modo 7                (este repo)          (TrackedObjects)
```

Este repo contiene **solo archivos nuevos** y se superpone al árbol de `Adas-agosto26`. No se copió el
original (tiene credenciales en `utils/connection_conf.py` y este repo es público).

## Qué resuelve

| Tarea | Dónde |
|---|---|
| 1. ByteTrack / SORT sobre las detecciones de `AsyncADASDetector` | `ADASCore/tracking/byte_tracker.py`, `kalman.py`, `assignment.py` |
| 1b. El **ID se conserva al pasar de una cámara a otra** (sin duplicados) | `ADASCore/tracking/identity.py`, `multi_tracker.py` |
| 2. Vector de movimiento sobre N fotogramas y TTC | `ADASCore/tracking/motion.py`, `geometry.py` |
| 3. Esquema `TrackedObjects.proto` y transmisión por eCAL | `ADASCore/protos/TrackedObjects.proto`, `ADASCore/interfaces/ecal_tracking_interface.py`, `ADASCore/main_tracker.py` |

### Cómo funciona

* **ID local (por cámara).** ByteTrack en dos pasadas (cajas de alta y de baja confianza) con filtro de
  Kalman; `--algorithm sort` usa una sola pasada. Solo asocia objetos de la misma familia de clase
  (persona / vehículo / moto / animal / objeto).
* **ID global (entre cámaras).** Las cámaras no se solapan, así que un objeto que sale de una cámara cae en una
  zona ciega y reaparece en otra. Mientras está fuera de vista el ID se conserva y su posición se extrapola
  (estado `PREDICTED`). Al aparecer un track nuevo se le asigna el ID "fuera de vista" que sea compatible por
  **cinemática** (dos modelos: línea recta y órbita a distancia constante) y por **clase**. Si dos cámaras llegan a
  solaparse, los duplicados cercanos se fusionan.
* **Movimiento y TTC.** Regresión lineal ponderada de la posición (marco EGO CAR) sobre los últimos
  `N` fotogramas (`--window`, def. 10), suavizada. El TTC es el instante en que la trayectoria entra al rectángulo
  del EGO CAR (ensanchado por un margen): un objeto que pasa de lado **no** cuenta como colisión.
  Riesgo: `WARNING` si TTC < 3.0 s, `CRITICAL` si TTC < 1.5 s.
* **Cajas recortadas por el borde.** `build_detection` calcula la distancia con el ancho de la caja; si la caja toca el
  borde del frame el ancho es menor al real y la distancia sale mal (errores de 0.5 a 12 m en pruebas). Esas
  observaciones se marcan `truncated`, no entran al historial de movimiento ni al traspaso de ID, y un track nuevo
  recortado espera hasta `truncation_grace_s` por una medición fiable.
* **Relojes.** Cada nodo edge tiene su propio reloj: `ClockAligner` alinea los timestamps de cada stream al reloj de
  este nodo.

## Instalación (superponer sobre el original)

Copia el contenido de este repo encima de una copia de `Adas-agosto26` (los archivos son nuevos, no pisan ninguno):

```bash
git clone https://github.com/<tu-usuario>/Adas-agosto26.git && cd Adas-agosto26
git clone --branch feature/tracking-module https://github.com/Ricardo-Villican/ADASProject-TrackingModule.git /tmp/tracking
cp -r /tmp/tracking/ADASCore/. ADASCore/
cp -r /tmp/tracking/tools .  && cp -r /tmp/tracking/tests .
git apply /tmp/tracking/patches/0001-dockerfile-compilar-TrackedObjects.patch   # la imagen compila también TrackedObjects.proto
```

Sin el parche la imagen sigue funcionando: se usa el `TrackedObjects_pb2.py` ya incluido (generado en el mismo estilo que
`imagen_pb2.py`). El parche solo hace que `protoc` lo regenere con el runtime de la imagen.

## Ejecutar

Desde `ADASCore/` (o con `PYTHONPATH=/app/ADASCore`, como en los contenedores):

```bash
python3 main_tracker.py --streams 1 2 3 4                    # ByteTrack, N=10
python3 main_tracker.py --streams 1 2 --algorithm sort --window 15 --ttc-critical 1.0
python3 tools/track_listener.py --min-risk 1                 # ver lo que publica (solo AVISO/CRITICO)
```

En Docker, igual que los demás nodos: `--network host --ipc host` y los mismos montajes de `ecal.ini`. El nodo solo lee
`msg.objects`, no decodifica video: corre en la imagen ligera `adas:pi5`.

La entrada debe traer detecciones: cámaras con `--edge-ai` o el relay del Modo 7. Un stream de video crudo sin IA se
ignora y se avisa una vez.

### Usarlo dentro de un proceso (sin eCAL)

```python
from tracking import MultiCameraTracker
tracker = MultiCameraTracker()
detections, age = detector.get(stream_id)            # AsyncADASDetector
scene = tracker.update(stream_id, detections, time.time(), frame_width=frame.shape[1])
for o in scene:                                       # o.track_id, o.ttc_s, o.risk, o.vx, o.vy ...
    ...
```

## Esquema `TrackedObjects`

Topic `adas_tracked_objects`, package `adas.tracking`, separado de `imagen.proto`. Cada mensaje trae la **escena
completa de todas las cámaras**, ordenada por riesgo y TTC. Marco EGO CAR: X = derecha, Y = frente, en metros.

| Campo de `TrackedObject` | Significado |
|---|---|
| `track_id` | ID **global** persistente entre cámaras |
| `camera_id`, `local_track_id` | última cámara que lo vio y su ID local |
| `state` | `VISIBLE` o `PREDICTED` (fuera de vista, posición extrapolada) |
| `position`, `dist_m`, `x1..y2` | posición, distancia y caja en pixeles (0 si `PREDICTED`) |
| `velocity`, `speed_mps`, `heading_deg` | vector de movimiento (0° = frente, 90° = izquierda, ±180° = atrás) |
| `closing_speed_mps`, `ttc_s`, `risk` | TTC (`-1` = sin colisión prevista) y nivel de riesgo |
| `history_samples`, `age_s`, `seconds_since_seen` | calidad de la estimación |
| `camera_handoffs`, `camera_path` | cuántas veces cambió de cámara y por cuáles pasó |

## Ajuste de parámetros

Todo está en `ADASCore/tracking/config.py` (`TrackingConfig`); las opciones más usadas también son flags de
`main_tracker.py`.

| Parámetro | Def. | Cuándo moverlo |
|---|---|---|
| `max_gap_s` | 4.0 | tiempo máximo en la zona ciega para recuperar el ID; subir si los objetos tardan más en cruzar |
| `handoff_radius_m`, `handoff_growth_mps` | 0.35 / 0.40 | tolerancia espacial del traspaso; subir si se pierden IDs, bajar si se intercambian |
| `truncation_grace_s` | 2.5 | espera por una caja no recortada; los objetos anchos (autos) tardan más |
| `history_window` | 10 | N fotogramas del vector de movimiento: más N = menos ruido, más retraso |
| `ttc_warning_s`, `ttc_critical_s` | 3.0 / 1.5 | umbrales de riesgo |
| `lost_buffer_s` | 1.0 | cuánto sobrevive un ID local sin verse dentro de la misma cámara |

## Pruebas

```bash
pip install -r requirements-test.txt
python3 -m pytest tests/tracking -q                                    # 86 pruebas (+1 de integración opcional), sin eCAL ni cámaras
ADASCORE_PATH=/ruta/a/Adas-agosto26/ADASCore python3 -m pytest tests/tracking/test_integration_adascore.py
```

La prueba de integración copia el original a una carpeta temporal (no lo modifica) y pasa detecciones reales de
`build_detection` por el formato de red `VideoFrame`.

## Limitaciones

* **eCAL, Hailo y cámaras reales no se probaron.** Las pruebas usan un eCAL simulado y un simulador de cámaras que
  invierte `build_detection`. El camino `rabbitmq` de la salida no está probado.
* **Los umbrales son valores de partida para el modelo a escala**; afínalos con grabaciones reales.
* **La re-identificación usa cinemática y clase, no apariencia**: el stream trae solo cajas, no píxeles. Dos objetos de la
  misma clase que salen juntos de una cámara pueden intercambiar sus IDs.
* **No hay calibración de cámara.** Solo existe la focal usada para la distancia, así que la velocidad y el TTC heredan su
  error. La distancia de cajas recortadas por el borde no es fiable (ver arriba).
* Un resultado de IA idéntico al anterior se descarta (el detector asíncrono lo repite); si pasan `dedupe_refresh_s` sin
  cambios se acepta igual, para que un objeto quieto no caduque.
