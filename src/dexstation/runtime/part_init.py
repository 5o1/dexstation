"""Motion owned by a running collection session, one action per robot part."""
from concurrent.futures import Future
from dataclasses import dataclass
import math

import numpy as np

from dexstation.control.arm_init import arm_init_part_duration_ms
from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.control.hand_init import HAND_INIT_HZ, HAND_INIT_STEPS, open_motor_sample, open_motor_target
from dexstation.control.rollout_preflight import DEFAULT_SETTLE_MS
from dexstation.examples.ar5_g20.mapping import (
    G20_JOINT_NAMES, joint_positions_to_motor_positions, motor_positions_to_joint_positions,
)


@dataclass
class PartInit:
    part: str
    hardware: bool
    requested_at: float
    enabled_before: bool | None = None
    start_at: float | None = None
    duration_s: float = 0.
    solution: Future | None = None
    initial: object = None
    goal: object = None
    sample: int = -1
    next_arm_sample: float = 0.

    def advance(self, controller, now):
        backend, spec = controller.backend, controller.scene.spec
        side, kind = self.part.split('_')
        if self.hardware:
            backend.check_part_init(self.part)
        if self.start_at is None:
            if kind == 'arm':
                if not self.solution.done():
                    return False
                self.goal = np.asarray(self.solution.result())
                arm = getattr(spec, self.part)
                if self.hardware:
                    initial = backend.init_arm_position(self.part)
                    if initial is None:
                        if now - self.requested_at >= 10:
                            raise RuntimeError('Timed out waiting for measured arm joints.')
                        return False
                else:
                    initial = controller.init_reference(self.part)
                self.initial = np.asarray(initial)
                duration_ms = arm_init_part_duration_ms(arm, self.initial, self.goal)
                goal = ArmCommand(side, tuple(self.goal.tolist()), now)
                controller.gate.check_init_target(goal)
                self.duration_s = duration_ms / 1000
                if self.hardware:
                    backend.issue_arm_init(goal, initial, duration_ms)
                    controller.set_init_reference(goal)
                    self.duration_s += DEFAULT_SETTLE_MS / 1000
                    now = backend.clock()
            elif self.hardware:
                # ControlGate passes hand goals unchanged. The watchdog owns
                # measured motor counts, recovery, and 20 Hz frame issue.
                if not backend.issue_hand_init(self.part):
                    if now - self.requested_at >= 10:
                        raise RuntimeError('Timed out waiting for the hand writer.')
                    return False
            else:
                self.initial = joint_positions_to_motor_positions(side, controller.init_reference(self.part),
                                                                  G20_JOINT_NAMES, hand_model=spec.hand_model)
                self.goal = open_motor_target(side, self.initial, hand_model=spec.hand_model)
                self.duration_s = HAND_INIT_STEPS / HAND_INIT_HZ
            self.start_at = now

        elapsed = now - self.start_at
        if self.hardware:
            return (backend.hand_init_complete(self.part) if kind == 'hand' else elapsed >= self.duration_s)

        if kind == 'arm':
            if now >= self.next_arm_sample or elapsed + 1e-9 >= self.duration_s:
                fraction = 1. if elapsed + 1e-9 >= self.duration_s else elapsed / self.duration_s
                q = self.initial + fraction * (self.goal - self.initial)
                controller.apply_init_target(ArmCommand(side, tuple(q.tolist()), now))
                self.next_arm_sample = now + 1 / controller.options.rate_hz
        else:
            step = min(HAND_INIT_STEPS - 1, math.floor(elapsed * HAND_INIT_HZ + 1e-8))
            if step != self.sample:
                counts = open_motor_sample(self.initial, self.goal, step)
                q = motor_positions_to_joint_positions(side, counts, G20_JOINT_NAMES, hand_model=spec.hand_model)
                command = HandCommand(side, dict(zip(G20_JOINT_NAMES, q, strict=True)), now, tuple(counts))
                controller.gate.check_init_target(command)
                controller.apply_init_target(command)
                self.sample = step
        return elapsed + 1e-9 >= self.duration_s
