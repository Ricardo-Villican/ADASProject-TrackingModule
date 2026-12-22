"""
Nodo `main_tracker.py` y la interfaz eCAL con un eCAL FALSO.

En el entorno de pruebas no hay eCAL real: se reemplazan `ecal.core.*` y los módulos del proyecto
original (`interfaces.middleware_factory`, `utils.connection_conf`) por dobles. Esto prueba el cableado
del nodo (suscripción -> cola -> pipeline -> publicación -> cierre), NO el transporte eCAL.
"""

import _thread
import importlib
import signal
import sys
import threading
import time
import types

import pytest

from sim import FRAME_W, orbit, project
from protos import TrackedObjects_pb2 as pb
from tracking.codec import object_from_proto


class StubProtoPublisher:
    instances = []

    def __init__(self, topic, proto_type):
        self.topic, self.proto_type, self.sent = topic, proto_type, []
        StubProtoPublisher.instances.append(self)

    def send(self, msg):
        self.sent.append(pb.TrackedObjects.FromString(msg.SerializeToString()))     # como si viajara por la red


class StubProtoSubscriber:
    def __init__(self, topic, proto_type):
        self.topic, self.proto_type, self.callback = topic, proto_type, None

    def _on_receive(self, topic_name, msg, time_stamp):          # lo que parchea patch_ecal_bytes_compat
        self.received = msg
        if self.callback:
            self.callback(topic_name, msg, time_stamp)

    def set_callback(self, cb):
        self.callback = cb


@pytest.fixture
def ecal_env(monkeypatch):
    core = types.ModuleType("ecal.core.core")
    core.state = {"init": None, "final": 0}
    core.initialize = lambda *a: core.state.__setitem__("init", a)
    core.initialized = lambda: core.state["init"] is not None and not core.state["final"]
    core.finalize = lambda: core.state.__setitem__("final", core.state["final"] + 1)
    pub_mod = types.ModuleType("ecal.core.publisher")
    pub_mod.ProtoPublisher = StubProtoPublisher
    sub_mod = types.ModuleType("ecal.core.subscriber")
    sub_mod.ProtoSubscriber = StubProtoSubscriber
    pkg_ecal, pkg_core = types.ModuleType("ecal"), types.ModuleType("ecal.core")
    pkg_ecal.__path__, pkg_core.__path__ = [], []
    for name, mod in (("ecal", pkg_ecal), ("ecal.core", pkg_core), ("ecal.core.core", core),
                      ("ecal.core.publisher", pub_mod), ("ecal.core.subscriber", sub_mod)):
        monkeypatch.setitem(sys.modules, name, mod)

    # Doble del resto del proyecto original (solo existe cuando se superpone este módulo a su árbol).
    subscribers = {}

    def create_subscriber(topic, callback, component):
        subscribers[topic] = callback
        return types.SimpleNamespace(close=lambda: subscribers.setdefault("_closed", []).append(topic))

    mf = types.ModuleType("interfaces.middleware_factory")
    mf.create_subscriber = create_subscriber
    utils = types.ModuleType("utils")
    utils.__path__ = []
    conf = types.ModuleType("utils.connection_conf")
    conf.TOPIC_PREFIX, conf.MIDDLEWARE_TYPE = "webcam_stream", "ecal"
    monkeypatch.setitem(sys.modules, "interfaces.middleware_factory", mf)
    monkeypatch.setitem(sys.modules, "utils", utils)
    monkeypatch.setitem(sys.modules, "utils.connection_conf", conf)
    for name in ("interfaces.ecal_tracking_interface", "main_tracker"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    StubProtoPublisher.instances.clear()

    old_term = signal.getsignal(signal.SIGTERM)
    yield types.SimpleNamespace(core=core, subscribers=subscribers)
    signal.signal(signal.SIGTERM, old_term)


def video_frame(objects, ts, n):
    return types.SimpleNamespace(objects=objects, timestamp=ts, frame_number=n, width=FRAME_W,
                                 is_metadata_only=True, ai_fps=30.0, inference_ms=8.0)


def test_publisher_serializes_counts_and_does_not_finalize_on_close(ecal_env, capsys):
    iface = importlib.import_module("interfaces.ecal_tracking_interface")
    pub = iface.EcalTracksPublisher("adas_tracked_objects", "ADAS-Tracker")
    assert ecal_env.core.state["init"] is not None
    msg = pb.TrackedObjects(sequence=7, algorithm="bytetrack")
    info = pub.send(msg)
    assert info["size"] == msg.ByteSize() and pub.sent_count == 1
    assert StubProtoPublisher.instances[0].topic == "adas_tracked_objects"
    assert StubProtoPublisher.instances[0].sent[0].sequence == 7
    pub.close()
    assert ecal_env.core.state["final"] == 0                    # close() no cierra eCAL para los demás
    iface.finalize()
    assert ecal_env.core.state["final"] == 1
    assert "1 mensajes TrackedObjects" in capsys.readouterr().out


def test_subscriber_callback_errors_never_escape_and_bytes_patch_is_idempotent(ecal_env, capsys):
    iface = importlib.import_module("interfaces.ecal_tracking_interface")
    got = []
    sub = iface.EcalTracksSubscriber("adas_tracked_objects", lambda t, m, ts: got.append(m))
    sub.sub._on_receive("adas_tracked_objects", bytearray(b"abc"), 1)      # eCAL entrega bytearray
    assert got == [b"abc"] and isinstance(got[0], bytes)
    iface.patch_ecal_bytes_compat()
    iface.patch_ecal_bytes_compat()
    sub.sub._on_receive("t", bytearray(b"x"), 2)
    assert got[-1] == b"x" and len(got) == 2                     # no se aplicó el parche dos veces

    bad = iface.EcalTracksSubscriber("t2", lambda *a: 1 / 0)
    bad._on_message("t2", object(), 0.0)                         # no debe lanzar
    assert "Error en callback" in capsys.readouterr().out
    bad.close()
    bad._on_message("t2", object(), 0.0)                         # cerrado: se ignora sin error


def test_main_tracker_end_to_end_with_fake_ecal(ecal_env, capsys):
    main_tracker = importlib.import_module("main_tracker")
    yaws = {1: 0.0, 3: 90.0}
    traj = orbit(2.0, 10, -30)          # cruza la zona ciega de cámara 1 a cámara 3 en ~1.4 s
    errors = []

    def feeder():
        try:
            deadline = time.time() + 5
            while not {"webcam_stream_1", "webcam_stream_3"} <= set(ecal_env.subscribers):
                assert time.time() < deadline, "el nodo no se suscribió a tiempo"
                time.sleep(0.01)
            t0 = time.time()
            for k in range(int(3.2 * 30)):
                t = k / 30
                for cam in (1, 3):
                    p = project(*traj(t), cam, 0, yaws=yaws)
                    ecal_env.subscribers[f"webcam_stream_{cam}"](
                        f"webcam_stream_{cam}", video_frame([p] if p else [], 90000.0 * cam + t, k), 0)
                # ritmo real: el reloj de recepción debe avanzar igual que el del simulador
                time.sleep(max(0.0, t0 + (k + 1) / 30 - time.time()))
            deadline = time.time() + 5
            while not StubProtoPublisher.instances[0].sent and time.time() < deadline:
                time.sleep(0.01)
        except BaseException as e:                              # noqa: BLE001
            errors.append(e)
        finally:
            _thread.interrupt_main()                            # equivale a Ctrl+C en el nodo

    th = threading.Thread(target=feeder, daemon=True)
    th.start()
    rc = main_tracker.main(["--streams", "1", "3", "--yaws", "1:0,3:90", "--stats-interval", "0.5"])
    th.join(timeout=5)
    out = capsys.readouterr().out

    assert not errors, errors
    assert rc == 0
    assert "Suscrito a 'webcam_stream_1'" in out and "Tracker finalizado" in out
    sent = StubProtoPublisher.instances[0].sent
    assert sent and all(m.algorithm == "bytetrack" for m in sent)
    assert [m.sequence for m in sent] == sorted(m.sequence for m in sent)
    ids = {object_from_proto(o).track_id for m in sent for o in m.objects}
    assert ids == {1}                                           # un solo ID global entre las dos cámaras
    assert any(set(object_from_proto(o).camera_path) == {1, 3} for m in sent for o in m.objects)
    assert ecal_env.core.state["final"] == 1                    # eCAL se cierra una vez, al terminar
    assert sorted(ecal_env.subscribers["_closed"]) == ["webcam_stream_1", "webcam_stream_3"]


def test_argument_validation():
    import main_tracker as mt
    with pytest.raises(SystemExit):
        mt.parse_arguments(["--streams", "5"])
    with pytest.raises(SystemExit):
        mt.parse_arguments(["--yaws", "1-0"])
    assert mt.parse_arguments(["--yaws", "1:0,2:180"]).yaws == {1: 0.0, 2: 180.0}
