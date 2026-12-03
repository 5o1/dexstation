"""The workstation G20 open pose and its motor-space trajectory."""
import math

from dexstation.examples.ar5_g20.mapping import (
    G20_COMMAND_SOURCE_INDEX, joint_positions_to_motor_positions,
)

HAND_INIT_HZ = 20
HAND_INIT_MOVE_STEPS = 8 * HAND_INIT_HZ
HAND_INIT_STEPS = HAND_INIT_MOVE_STEPS + 3 * HAND_INIT_HZ // 2


def open_motor_target(side, initial, *, hand_model):
    target = list(initial)
    zero = joint_positions_to_motor_positions(side, {}, hand_model=hand_model)
    for slot, source in enumerate(G20_COMMAND_SOURCE_INDEX[side]):
        if source is not None:
            target[slot] = round(zero[slot])
    target[5] = 255
    return target


def open_motor_sample(initial, target, step):
    fraction = min(1., step / (HAND_INIT_MOVE_STEPS - 1))
    blend = (1. - math.cos(math.pi * fraction)) / 2.
    return [round(a + blend * (b - a)) if a is not None else b
            for a, b in zip(initial, target, strict=True)]
