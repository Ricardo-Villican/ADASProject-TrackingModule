#!/usr/bin/env python3
"""
Genera ADASCore/protos/TrackedObjects_pb2.py a partir de TrackedObjects.proto.

Por qué no basta `protoc --python_out`: un protoc moderno emite una cabecera que EXIGE un
runtime de protobuf igual o más nuevo (`ValidateProtobufRuntimeVersion`). El resto del
proyecto usa el estilo de `protos/imagen_pb2.py` (descriptor serializado + `_builder`),
que funciona con protobuf >= 3.20 y con el runtime que instale la imagen Docker. Este script
compila el .proto con protoc, toma el descriptor serializado y lo envuelve en ese mismo estilo.

    pip install grpcio-tools protobuf
    python3 tools/generate_pb2.py

La imagen Docker regenera de todos modos el módulo con el protoc del sistema
(ver patches/0001-dockerfile-compilar-TrackedObjects.patch).
"""

import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PROTO_DIR = ROOT / "ADASCore" / "protos"
PROTO_FILE = "TrackedObjects.proto"
OUT_FILE = PROTO_DIR / "TrackedObjects_pb2.py"

HEADER = '''# -*- coding: utf-8 -*-
# Generated equivalent of: protoc --proto_path=protos --python_out=protos protos/TrackedObjects.proto
# source: TrackedObjects.proto
# (generado con tools/generate_pb2.py; mismo estilo que protos/imagen_pb2.py)
"""Generated protocol buffer code."""
from google.protobuf.internal import builder as _builder
from google.protobuf import descriptor as _descriptor
from google.protobuf import descriptor_pool as _descriptor_pool
from google.protobuf import symbol_database as _symbol_database
# @@protoc_insertion_point(imports)

_sym_db = _symbol_database.Default()


DESCRIPTOR = _descriptor_pool.Default().AddSerializedFile({serialized})

_globals = globals()
_builder.BuildMessageAndEnumDescriptors(DESCRIPTOR, _globals)
_builder.BuildTopDescriptorsAndMessages(DESCRIPTOR, 'TrackedObjects_pb2', _globals)
# @@protoc_insertion_point(module_scope)
'''


def main() -> int:
    try:
        from grpc_tools import protoc
        from google.protobuf import descriptor_pb2
    except ImportError:
        print("Faltan dependencias: pip install grpcio-tools protobuf", file=sys.stderr)
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        desc_path = os.path.join(tmp, "TrackedObjects.desc")
        include = os.path.join(os.path.dirname(protoc.__file__), "_proto")
        rc = protoc.main([
            "protoc",
            f"--proto_path={PROTO_DIR}",
            f"--proto_path={include}",
            f"--descriptor_set_out={desc_path}",
            PROTO_FILE,
        ])
        if rc != 0:
            print("protoc falló", file=sys.stderr)
            return rc
        fds = descriptor_pb2.FileDescriptorSet()
        with open(desc_path, "rb") as fh:
            fds.ParseFromString(fh.read())

    serialized = fds.file[0].SerializeToString()
    OUT_FILE.write_text(HEADER.format(serialized=repr(serialized)), encoding="utf-8")
    print(f"✅ {OUT_FILE.relative_to(ROOT)} ({len(serialized)} bytes de descriptor)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
