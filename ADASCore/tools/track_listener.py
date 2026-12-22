"""
Listener de TrackedObjects: imprime lo que publica el nodo de tracking (útil para verificar la red
y como ejemplo de consumidor, p. ej. para el BEV o las alertas).

    python3 tools/track_listener.py                       # toda la escena
    python3 tools/track_listener.py --min-risk 1          # solo WARNING y CRITICAL
    python3 tools/track_listener.py --topic adas_tracked_objects --every 5

Ejecutar desde ADASCore/ (o con PYTHONPATH=/app/ADASCore, como en los contenedores).
"""

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from interfaces.ecal_tracking_interface import (DEFAULT_TOPIC, EcalTracksSubscriber,  # noqa: E402
                                                finalize)
from tracking.codec import object_from_proto  # noqa: E402

RISK = {0: "ok", 1: "AVISO", 2: "CRITICO"}


def main():
    p = argparse.ArgumentParser(description="Imprime los TrackedObjects publicados por main_tracker.py")
    p.add_argument("--topic", default=DEFAULT_TOPIC)
    p.add_argument("--min-risk", type=int, choices=[0, 1, 2], default=0,
                   help="Solo objetos con este riesgo o mayor (0 = todos)")
    p.add_argument("--every", type=int, default=1, help="Imprime 1 de cada N mensajes")
    args = p.parse_args()

    counter = [0]

    def on_tracks(topic, msg, ts):
        counter[0] += 1
        if counter[0] % args.every:
            return
        objs = [object_from_proto(o) for o in msg.objects]
        objs = [o for o in objs if o.risk >= args.min_risk]
        print(f"\n#{msg.sequence} cam_origen={msg.source_camera} algoritmo={msg.algorithm} "
              f"N={msg.history_window} proc={msg.processing_ms:.2f}ms objetos={len(objs)}")
        for o in objs:
            ttc = f"{o.ttc_s:5.2f}s" if o.ttc_s is not None else "  --- "
            state = "VISIBLE  " if o.visible else f"PREDICHO {o.seconds_since_seen:.1f}s"
            print(f"  ID {o.track_id:>3} {o.label:<9} cam={o.camera_id} {state} "
                  f"pos=({o.x:+.2f},{o.y:+.2f})m v=({o.vx:+.2f},{o.vy:+.2f})m/s "
                  f"TTC={ttc} [{RISK[o.risk]}] traspasos={o.camera_handoffs} ruta={list(o.camera_path)}")

    sub = EcalTracksSubscriber(args.topic, on_tracks)
    print(f"👂 Escuchando '{args.topic}' (Ctrl+C para salir)")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        sub.close()
        finalize()


if __name__ == "__main__":
    main()
