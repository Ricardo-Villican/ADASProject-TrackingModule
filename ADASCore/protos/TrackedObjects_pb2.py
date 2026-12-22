# -*- coding: utf-8 -*-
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


DESCRIPTOR = _descriptor_pool.Default().AddSerializedFile(b'\n\x14TrackedObjects.proto\x12\radas.tracking""\n\x04Vec2\x12\x0c\n\x01x\x18\x01 \x01(\x02R\x01x\x12\x0c\n\x01y\x18\x02 \x01(\x02R\x01y"\xff\x05\n\rTrackedObject\x12\x19\n\x08track_id\x18\x01 \x01(\x03R\x07trackId\x12\x1b\n\tcamera_id\x18\x02 \x01(\x05R\x08cameraId\x12$\n\x0elocal_track_id\x18\x03 \x01(\x05R\x0clocalTrackId\x12\x15\n\x06cls_id\x18\x04 \x01(\x05R\x05clsId\x12\x14\n\x05label\x18\x05 \x01(\tR\x05label\x12\x12\n\x04conf\x18\x06 \x01(\x02R\x04conf\x12/\n\x05state\x18\x07 \x01(\x0e2\x19.adas.tracking.TrackStateR\x05state\x12\x0e\n\x02x1\x18\x08 \x01(\x05R\x02x1\x12\x0e\n\x02y1\x18\t \x01(\x05R\x02y1\x12\x0e\n\x02x2\x18\n \x01(\x05R\x02x2\x12\x0e\n\x02y2\x18\x0b \x01(\x05R\x02y2\x12/\n\x08position\x18\x0c \x01(\x0b2\x13.adas.tracking.Vec2R\x08position\x12\x15\n\x06dist_m\x18\r \x01(\x02R\x05distM\x12/\n\x08velocity\x18\x0e \x01(\x0b2\x13.adas.tracking.Vec2R\x08velocity\x12\x1b\n\tspeed_mps\x18\x0f \x01(\x02R\x08speedMps\x12\x1f\n\x0bheading_deg\x18\x10 \x01(\x02R\nheadingDeg\x12*\n\x11closing_speed_mps\x18\x11 \x01(\x02R\x0fclosingSpeedMps\x12\x13\n\x05ttc_s\x18\x12 \x01(\x02R\x04ttcS\x120\n\x04risk\x18\x13 \x01(\x0e2\x1c.adas.tracking.CollisionRiskR\x04risk\x12\'\n\x0fhistory_samples\x18\x14 \x01(\x05R\x0ehistorySamples\x12\x13\n\x05age_s\x18\x15 \x01(\x02R\x04ageS\x12,\n\x12seconds_since_seen\x18\x16 \x01(\x02R\x10secondsSinceSeen\x12\'\n\x0fcamera_handoffs\x18\x17 \x01(\x05R\x0ecameraHandoffs\x12\x1f\n\x0bcamera_path\x18\x18 \x03(\x05R\ncameraPath"\xec\x02\n\x0eTrackedObjects\x12\x1c\n\ttimestamp\x18\x01 \x01(\x01R\ttimestamp\x12\x1a\n\x08sequence\x18\x02 \x01(\x03R\x08sequence\x12#\n\rsource_camera\x18\x03 \x01(\x05R\x0csourceCamera\x12.\n\x13source_frame_number\x18\x04 \x01(\x03R\x11sourceFrameNumber\x12)\n\x10source_timestamp\x18\x05 \x01(\x01R\x0fsourceTimestamp\x12#\n\rprocessing_ms\x18\x06 \x01(\x02R\x0cprocessingMs\x12\x1c\n\talgorithm\x18\x07 \x01(\tR\talgorithm\x12%\n\x0ehistory_window\x18\x08 \x01(\x05R\rhistoryWindow\x126\n\x07objects\x18\t \x03(\x0b2\x1c.adas.tracking.TrackedObjectR\x07objects*]\n\nTrackState\x12\x1b\n\x17TRACK_STATE_UNSPECIFIED\x10\x00\x12\x17\n\x13TRACK_STATE_VISIBLE\x10\x01\x12\x19\n\x15TRACK_STATE_PREDICTED\x10\x02*a\n\rCollisionRisk\x12\x17\n\x13COLLISION_RISK_NONE\x10\x00\x12\x1a\n\x16COLLISION_RISK_WARNING\x10\x01\x12\x1b\n\x17COLLISION_RISK_CRITICAL\x10\x02b\x06proto3')

_globals = globals()
_builder.BuildMessageAndEnumDescriptors(DESCRIPTOR, _globals)
_builder.BuildTopDescriptorsAndMessages(DESCRIPTOR, 'TrackedObjects_pb2', _globals)
# @@protoc_insertion_point(module_scope)
