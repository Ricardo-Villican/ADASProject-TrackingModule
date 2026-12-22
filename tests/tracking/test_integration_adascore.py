"""
Integración con el código REAL del proyecto original (opcional).

Se ejecuta solo si `ADASCORE_PATH` apunta a la carpeta `ADASCore/` del repo original (o de su fork):

    ADASCORE_PATH=/ruta/a/Adas-agosto26/ADASCore pytest tests/tracking/test_integration_adascore.py

Para no tocar el original, la prueba lo COPIA a una carpeta temporal, superpone encima los archivos de este
módulo y corre un script en un subproceso. Usa `build_detection`, `detections_to_proto` y `VideoFrame`
originales: lo que viaja por `webcam_stream_N`, con cajas enteras y distancias calculadas por el proyecto.
"""

import os
import shutil
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

ORIGINAL = os.environ.get("ADASCORE_PATH")
HERE = Path(__file__).resolve().parent
MODULE_ROOT = HERE.parents[1] / "ADASCore"

pytestmark = pytest.mark.skipif(not ORIGINAL or not Path(ORIGINAL, "img_processing").is_dir(),
                                reason="define ADASCORE_PATH con la carpeta ADASCore/ del proyecto original")

SCRIPT = textwrap.dedent('''
    import math, sys, json
    sys.path[:0] = [sys.argv[1], sys.argv[2]]            # overlay (ADASCore + módulo) y tests/tracking (sim.py)
    from sim import project, orbit, YAWS
    from img_processing.adas_geometry import build_detection
    from img_processing.video_serializer import detections_to_proto
    from protos import imagen_pb2, TrackedObjects_pb2 as tpb
    from tracking import TrackingConfig
    from tracking.pipeline import TrackingPipeline
    from tracking.codec import object_from_proto

    class Pub:
        def __init__(self): self.sent = []
        def send(self, m): self.sent.append(tpb.TrackedObjects.FromString(m.SerializeToString()))

    yaws = {1: 0.0, 3: 90.0}
    pub = Pub()
    t_now = [0.0]
    pipe = TrackingPipeline(TrackingConfig(camera_yaws_deg=yaws), pub, clock=lambda: t_now[0])
    traj = orbit(2.0, 10, -30)
    for k in range(int(3.2 * 30)):
        t = k / 30
        t_now[0] = t
        for cam in (1, 3):
            p = project(*traj(t), cam, 0, yaws=yaws)
            dets = []
            if p is not None:
                d = build_detection(int(p.x1), int(p.y1), int(p.x2), int(p.y2), 0, 0.8, "person", 640)
                dets = [d] if d else []
            frame = imagen_pb2.VideoFrame()
            frame.width, frame.height, frame.frame_number = 640, 480, k
            frame.timestamp = t + 1000.0 * cam              # cada nodo con su propio reloj
            frame.is_metadata_only = True
            frame.ai_fps, frame.inference_ms = 30.0, 8.0
            detections_to_proto(dets, frame)
            wire = imagen_pb2.VideoFrame.FromString(frame.SerializeToString())
            pipe.process(cam, wire, rx_time=t + 0.004)
    objs = [object_from_proto(o) for m in pub.sent for o in m.objects]
    print(json.dumps({"ids": sorted({o.track_id for o in objs}),
                      "paths": sorted({tuple(o.camera_path) for o in objs}),
                      "handoffs": pipe.stats["handoffs"], "created": pipe.stats["created"],
                      "published": len(pub.sent)}))
''')


def test_real_detections_over_the_real_wire_format_keep_one_id(tmp_path):
    overlay = tmp_path / "ADASCore"
    shutil.copytree(ORIGINAL, overlay, ignore=shutil.ignore_patterns("__pycache__", ".git"))
    shutil.copytree(MODULE_ROOT, overlay, dirs_exist_ok=True, ignore=shutil.ignore_patterns("__pycache__"))
    script = tmp_path / "run.py"
    script.write_text(SCRIPT)
    proc = subprocess.run([sys.executable, str(script), str(overlay), str(HERE)], capture_output=True,
                          text=True, timeout=120, cwd=tmp_path)
    assert proc.returncode == 0, proc.stderr[-2000:]
    import json
    res = json.loads(proc.stdout.strip().splitlines()[-1])
    assert res["ids"] == [1] and res["created"] == 1
    assert res["handoffs"] >= 1 and (1, 3) in [tuple(p) for p in res["paths"]]
    assert res["published"] > 50
