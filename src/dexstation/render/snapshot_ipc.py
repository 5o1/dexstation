"""Latest-state IPC with float64 robot arrays followed by JSON metadata."""

import json
from math import prod
from struct import Struct

import numpy as np


_MAGIC = b'DXS\x01'
_HEADER = Struct('<4sBB')
_FLOAT = np.dtype('<f8')
_FIELDS = (
    ('hand_q', (2, 21)),
    ('arm_q', (2, 7)),
    ('palm_pose_world', (2, 7)),
    ('fingertip_pose_world', (2, 5, 7)),
)


def pack_snapshot(state):
    metadata = dict(state)
    robot = metadata.get('robot')
    if isinstance(robot, dict):
        robot = metadata['robot'] = dict(robot)
    arrays = []

    def pack_arrays(fields):
        mask = 0
        for index, (key, shape) in enumerate(_FIELDS):
            if key in fields:
                values = np.asarray(fields[key])
                if values.shape == shape and values.dtype.kind == 'f':
                    arrays.append(values.astype(_FLOAT, copy=False).tobytes())
                    del fields[key]
                    mask |= 1 << index
        return mask

    state_mask = pack_arrays(metadata)
    robot_mask = pack_arrays(robot) if isinstance(robot, dict) else 0
    return b''.join((_HEADER.pack(_MAGIC, state_mask, robot_mask),
                     *arrays, json.dumps(metadata, separators=(',', ':')).encode()))


def unpack_snapshot(payload):
    if not payload.startswith(_MAGIC):
        return json.loads(payload)  # Scratch state written by an earlier producer.
    _, state_mask, robot_mask = _HEADER.unpack_from(payload)
    offset = _HEADER.size

    def unpack_arrays(mask):
        nonlocal offset
        fields = {}
        for index, (key, shape) in enumerate(_FIELDS):
            if mask & (1 << index):
                size = prod(shape)
                values = np.frombuffer(payload, _FLOAT, count=size, offset=offset)
                fields[key] = values.reshape(shape).tolist()
                offset += size * _FLOAT.itemsize
        return fields

    fields = unpack_arrays(state_mask)
    robot_fields = unpack_arrays(robot_mask)
    metadata = json.loads(payload[offset:])
    metadata.update(fields)
    if robot_fields:
        metadata['robot'].update(robot_fields)
    return metadata
