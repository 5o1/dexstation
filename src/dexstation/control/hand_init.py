"""The workstation G20 open pose and its motor-space trajectory."""
import math

from dexstation.examples.ar5_g20.mapping import (
    G20_COMMAND_SOURCE_INDEX, joint_positions_to_motor_positions,
)

HAND_INIT_HZ = 20
HAND_INIT_MOVE_STEPS = 8 * HAND_INIT_HZ
HAND_INIT_STEPS = HAND_INIT_MOVE_STEPS + 3 * HAND_INIT_HZ // 2

# Minimum joint-space change from zero that aligns the L25 G20 thumb distal
# axis with the four extended fingers. The mirrored chains use the same
# joint angles, and the mapping handles each hand's motor range and thumb IP.
_OPEN_THUMB_JOINTS = {
    'thumb_cmc_roll': 0.77165,
    'thumb_cmc_pitch': 0.303343383961,
    'thumb_mcp': 0.301189860013,
}


def open_motor_target(side, initial, *, hand_model):
    target = list(initial)
    motor_positions = joint_positions_to_motor_positions(side, _OPEN_THUMB_JOINTS, hand_model=hand_model)
    for slot, source in enumerate(G20_COMMAND_SOURCE_INDEX[side]):
        if source is not None:
            target[slot] = round(motor_positions[slot])
    return target


def open_motor_sample(initial, target, step):
    fraction = min(1., step / (HAND_INIT_MOVE_STEPS - 1))
    blend = (1. - math.cos(math.pi * fraction)) / 2.
    return [round(a + blend * (b - a)) if a is not None else b
            for a, b in zip(initial, target, strict=True)]
