"""Normalized workstation commands in joint radians."""

import dataclasses
import math
from dataclasses import dataclass
from typing import ClassVar

from dexstation.examples.ar5_g20 import mapping as g20_mapping
from dexstation.control.protocol import ArmCommandPacket, HandCommandPacket, PHYSICAL, require_hand_motor_convention


@dataclass(frozen=True)
class HandCommand:
    hand_motor_convention: ClassVar[str] = PHYSICAL
    side: str
    joint_positions: dict[str, float]
    stamp: float
    motor_positions: tuple[float, ...] | None = None


@dataclass(frozen=True)
class ArmCommand:
    side: str
    positions: tuple[float, ...]
    stamp: float
    raw_master_deg: tuple[float, ...] | None = None
    clamp_flags: dict | None = None


def command_from_event(event):
    """Restore an already-normalized event, without repeating the master mapping."""
    data = event.get('converted_command')
    if data is None or event.get('error'):
        return None
    if event['channel'].endswith('_hand'):
        return HandCommand(data['side'], dict(data['joint_positions']), data['stamp'],
                           None if data.get('motor_positions') is None else tuple(data['motor_positions']))
    if event['channel'].endswith('_arm'):
        return ArmCommand(data['side'], tuple(data['positions']), data['stamp'],
                          None if data.get('raw_master_deg') is None else tuple(data['raw_master_deg']),
                          data.get('clamp_flags'))
    return None


def _finite(value, label):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return value


def physical_hand_packet(packet):
    """Normalize a declared ingress packet; joint-radians bypass motor conversion."""
    if packet.format != "motor":
        return packet
    convention = require_hand_motor_convention(packet.hand_motor_convention)
    if convention == PHYSICAL:
        return packet
    return dataclasses.replace(packet, hand_motor_convention=PHYSICAL,
                               position=g20_mapping.convert_handcore_left5(packet.hand, packet.position))


def hand_command_from_packet(packet, *, reject_limits=False, preserve_joint_overshoot=False, hand_model=g20_mapping.L25_G20_HAND_MODEL):
    """Decode a physical motor vector or named radians to all 21 G20 joints."""
    if not isinstance(packet, HandCommandPacket):
        raise TypeError("packet must be a HandCommandPacket")
    if packet.format == "motor":
        if packet.hand_motor_convention not in (None, PHYSICAL):
            raise ValueError("normalize the hand motor packet at ingress before decoding")
        values = g20_mapping.motor_positions_to_joint_positions(packet.hand, packet.position, hand_model=hand_model)
    elif packet.format == "joint-radians":
        if len(packet.name) != len(packet.position):
            raise ValueError("joint-radians name and position lengths differ")
        by_name = dict(zip(packet.name, packet.position))
        independent = [name for name in g20_mapping.G20_JOINT_NAMES
                       if name not in g20_mapping.G20_MIMIC_JOINTS[packet.hand]]
        missing = [name for name in independent if name not in by_name]
        if missing:
            raise ValueError(f"joint-radians packet is missing independent joints: {missing}")
        if reject_limits:
            for name in independent:
                value = _finite(by_name[name], 'hand position')
                low, high = g20_mapping.G20_JOINT_LIMITS[packet.hand][name]
                if not low <= value <= high:
                    raise ValueError(f'hand joint limit: {name}; rejected, never clipped')
        independent_values = [_finite(by_name.get(name, 0.0), 'hand position') for name in g20_mapping.G20_JOINT_NAMES]
        values = g20_mapping.apply_mimic_joint_positions(
            packet.hand, independent_values, g20_mapping.G20_JOINT_NAMES, hand_model=hand_model,
            clamp=not preserve_joint_overshoot)
    else:
        raise ValueError(f"unsupported hand command format {packet.format!r}")
    return HandCommand(packet.hand, dict(zip(g20_mapping.G20_JOINT_NAMES, values)),
                       _finite(packet.stamp, "stamp"),
                       tuple(packet.position) if packet.format == "motor" else None)


def arm_command_from_packet(packet, mapper=None):
    """Convert an arm packet to the internal seven-radian command."""
    if not isinstance(packet, ArmCommandPacket):
        raise TypeError("packet must be an ArmCommandPacket")
    if packet.side not in {"left", "right"}:
        raise ValueError("arm side must be 'left' or 'right'")
    if len(packet.position) != 7:
        raise ValueError("arm command must have exactly 7 positions")
    if packet.representation == "master-deg":
        if mapper is None:
            raise ValueError("master-deg requires an arm mapper with explicit startup pose")
        return mapper.command(packet.side, packet.position, packet.stamp)
    return ArmCommand(packet.side, tuple(_finite(value, "arm position") for value in packet.position),
                      _finite(packet.stamp, "stamp"))


def command_part(command):
    return command.side + ('_arm' if isinstance(command, ArmCommand) else '_hand')
