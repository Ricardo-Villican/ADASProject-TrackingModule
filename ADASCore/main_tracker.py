"""
Nodo de Tracking - main_tracker.py

Se suscribe a los streams de detecciones que ya publican los nodos del clúster
(`webcam_stream_1..4`, producidos por AsyncADASDetector en los nodos Edge o en el relay del
Modo 7), y publica por eCAL el esquema `TrackedObjects`:

    * ByteTrack / SORT por cámara: IDs que no cambian de un frame a otro.
    * ID GLOBAL entre cámaras: un objeto que sale de una cámara y aparece en otra conserva su ID.
    * Vector de movimiento sobre los últimos N fotogramas y Time-To-Collision (TTC).

No infiere ni decodifica vídeo (solo lee `msg.objects`), así que corre en la imagen ligera
`adas:pi5` y en cualquier nodo de la subred. No modifica ningún nodo existente.

Ejemplos:
    python3 main_tracker.py --streams 1 2 3 4
    python3 main_tracker.py --streams 1 2 --algorithm sort --window 15 --ttc-critical 1.0

Para ver lo que publica:
    python3 tools/track_listener.py
"""

import argparse
import queue
import signal
import sys
import time

from tracking.config import ALGORITHMS, TrackingConfig
from tracking.geometry import blind_sector_deg, hfov_deg
from tracking.pipeline import TrackingPipeline


def stream_id_type(value: str) -> int:
    ivalue = int(value)
    if not 1 <= ivalue <= 4:
        raise argparse.ArgumentTypeError(f"Stream-id {ivalue} no válido. Usar valores entre 1 y 4")
    return ivalue


def yaws_type(value: str):
    """'1:0,2:180,3:90,4:-90' -> {1: 0.0, 2: 180.0, 3: 90.0, 4: -90.0}"""
    try:
        return {int(k): float(v) for k, v in (p.split(":") for p in value.split(","))}
    except ValueError as e:
        raise argparse.ArgumentTypeError("Formato: 1:0,2:180,3:90,4:-90") from e


def parse_arguments(argv=None):
    p = argparse.ArgumentParser(description="ADAS - Nodo de tracking (IDs persistentes + TTC)")
    p.add_argument('--streams', type=stream_id_type, nargs='+', default=[1, 2, 3, 4],
                   help='IDs de las cámaras a seguir (1-4)')
    p.add_argument('--input-prefix', type=str, default=None,
                   help='Prefijo de los topics de entrada (def. utils.connection_conf.TOPIC_PREFIX)')
    p.add_argument('--output-topic', type=str, default='adas_tracked_objects',
                   help='Topic donde se publica TrackedObjects')
    p.add_argument('--algorithm', choices=ALGORITHMS, default='bytetrack',
                   help='bytetrack (usa también cajas de baja confianza) o sort')
    p.add_argument('--window', type=int, default=None,
                   help='N fotogramas para el vector de movimiento (def. 10)')
    p.add_argument('--ttc-warning', type=float, default=None, help='TTC (s) de advertencia (def. 3.0)')
    p.add_argument('--ttc-critical', type=float, default=None, help='TTC (s) crítico (def. 1.5)')
    p.add_argument('--high-thresh', type=float, default=None, help='Confianza "alta" de ByteTrack (def. 0.5)')
    p.add_argument('--low-thresh', type=float, default=None, help='Confianza mínima usable (def. 0.1)')
    p.add_argument('--min-hits', type=int, default=None, help='Detecciones para confirmar un ID (def. 2)')
    p.add_argument('--lost-buffer', type=float, default=None,
                   help='Segundos que un ID local no visto sigue vivo (def. 1.0)')
    p.add_argument('--max-gap', type=float, default=None,
                   help='Segundos máximos fuera de vista para recuperar el ID entre cámaras (def. 4.0)')
    p.add_argument('--yaws', type=yaws_type, default=None,
                   help='Orientación de cada cámara en grados, ej. 1:0,2:180,3:90,4:-90 '
                        '(def. utils.pub_sub_conf.CAMERA_YAWS_DEG)')
    p.add_argument('--no-dedupe', action='store_true',
                   help='No descartar resultados de IA repetidos entre frames consecutivos')
    p.add_argument('--stats-interval', type=float, default=2.0, help='Segundos entre estadísticas')
    return p.parse_args(argv)


def build_config(args) -> TrackingConfig:
    return TrackingConfig.from_overrides(
        algorithm=args.algorithm, history_window=args.window, ttc_warning_s=args.ttc_warning,
        ttc_critical_s=args.ttc_critical, track_high_thresh=args.high_thresh,
        track_low_thresh=args.low_thresh, min_hits=args.min_hits, lost_buffer_s=args.lost_buffer,
        max_gap_s=args.max_gap, camera_yaws_deg=args.yaws,
        dedupe_identical_frames=False if args.no_dedupe else None)


def print_banner(args, cfg, input_prefix):
    try:
        from utils import pub_sub_conf
        hfov = hfov_deg(pub_sub_conf.FOCAL_LENGTH, pub_sub_conf.ADAS_REFERENCE_WIDTH_PX)
    except ImportError:
        hfov = hfov_deg(700.0, 640.0)
    yaws = {s: cfg.camera_yaws_deg.get(s, 0.0) for s in args.streams}
    blind = blind_sector_deg(yaws, hfov)
    print("=" * 50)
    print("🎯 ADAS - Nodo de Tracking")
    print(f"📥 Entrada : {[f'{input_prefix}_{s}' for s in args.streams]}")
    print(f"📤 Salida  : {args.output_topic}  (adas.tracking.TrackedObjects)")
    print(f"🧭 Algoritmo: {cfg.algorithm} | N={cfg.history_window} fotogramas | "
          f"TTC aviso/crítico = {cfg.ttc_warning_s}/{cfg.ttc_critical_s} s")
    print(f"📷 Cámaras: yaw={yaws} | FOV horizontal ≈ {hfov:.1f}° | "
          f"zona ciega entre cámaras ≈ {blind:.1f}°")
    if blind <= 0.5:
        print("   (las cámaras se solapan: se evitarán duplicados fusionando IDs cercanos)")
    print("=" * 50)


def main(argv=None):
    args = parse_arguments(argv)
    cfg = build_config(args)

    # Imports que necesitan el resto del proyecto / eCAL, diferidos para poder probar lo demás.
    from interfaces.middleware_factory import create_subscriber
    from interfaces.ecal_tracking_interface import (create_tracks_publisher, finalize,
                                                    patch_ecal_bytes_compat)
    from utils import connection_conf

    input_prefix = args.input_prefix or connection_conf.TOPIC_PREFIX
    stream_ids = sorted(set(args.streams))
    print_banner(args, cfg, input_prefix)

    inbox = queue.Queue(maxsize=512)
    dropped = [0]
    running = [True]

    def on_signal(signum, frame):
        running[0] = False
    signal.signal(signal.SIGTERM, on_signal)       # docker stop

    def make_callback(sid):
        def callback(topic_name, msg, time_stamp):
            # Corre en el hilo de eCAL: solo encola. Si el tracker se atrasa, se descarta lo MÁS VIEJO.
            item = (sid, time.time(), msg)
            try:
                inbox.put_nowait(item)
            except queue.Full:
                try:
                    inbox.get_nowait()
                except queue.Empty:
                    pass
                dropped[0] += 1
                inbox.put_nowait(item)
        return callback

    publisher = None
    subscribers = []
    try:
        publisher = create_tracks_publisher(args.output_topic, "ADAS-Tracker")
        pipeline = TrackingPipeline(cfg, publisher)

        patch_ecal_bytes_compat()
        for sid in stream_ids:
            topic = f"{input_prefix}_{sid}"
            subscribers.append(create_subscriber(topic, make_callback(sid), f"ADAS-Tracker-in-{sid}"))
            print(f"✅ Suscrito a '{topic}'")

        print("\n⏳ Esperando detecciones de las cámaras...")
        last_stats = time.time()
        last_rx = time.time()
        while running[0]:
            try:
                sid, rx_time, msg = inbox.get(timeout=0.25)
            except queue.Empty:
                if time.time() - last_rx > 0.5:
                    pipeline.heartbeat()           # sin tráfico: que los IDs sigan envejeciendo
                    last_rx = time.time() - 0.25
                continue
            last_rx = rx_time
            pipeline.process(sid, msg, rx_time)

            now = time.time()
            if now - last_stats >= args.stats_interval:
                last_stats = now
                s = pipeline.stats
                print(f"📊 Tracker | msgs {s['processed']} (repetidos {s['duplicates']}, "
                      f"sin IA {s['no_ai']}, descartados {dropped[0]}) | IDs activos {s['active_ids']} | "
                      f"creados {s['created']} traspasos {s['handoffs']} fusiones {s['merges']}")

    except KeyboardInterrupt:
        print("\n🛑 Tracker detenido por el usuario")
    except Exception as e:                          # noqa: BLE001
        print(f"❌ Error en el tracker: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        for sub in subscribers:
            try:
                sub.close()
            except Exception as e:                  # noqa: BLE001
                print(f"⚠️ Error cerrando suscriptor: {e}")
        if publisher is not None:
            try:
                publisher.close()
            except Exception as e:                  # noqa: BLE001
                print(f"⚠️ Error cerrando publicador: {e}")
        try:
            finalize()
        except Exception:                           # noqa: BLE001
            pass
        print("✅ Tracker finalizado")
    return 0


if __name__ == "__main__":
    sys.exit(main())
