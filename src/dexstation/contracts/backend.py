"""Backend protocol and a deterministic, non-physical in-memory fake (§9)."""

from copy import deepcopy
from dataclasses import dataclass
from typing import Protocol, TypedDict, runtime_checkable

import numpy as np



class ControlTickError(ValueError):
    pass


@dataclass
class RobotObservation:
    sim_time_s: float
    wall_time_ns: int
    hand_q: np.ndarray | list[list[float] | None] | None
    arm_q: np.ndarray
    palm_pose_world: np.ndarray
    fingertip_pose_world: np.ndarray
    robot_contact: bool


@dataclass
class StepObservation:
    robot: RobotObservation
    task: dict[str, object]
    object_poses: dict[str, list[float]]
    control: dict[str, dict[str, str]] | None = None


class ReaderSnapshot(TypedDict):
    values: object
    available_mask: object
    valid: bool
    synced_through_ns: int
    events: list
    gaps: list
    device: dict


class Reader(Protocol):
    """Real task observation reader from session attach through backend close.

    The factory receives a binding with device and ledger_path. When ledger_path
    is set, the reader appends raw [mono_ns, type, code, value] records as JSONL.
    The clock callable and all *_ns fields use host monotonic nanoseconds.
    """

    def snapshot(self) -> ReaderSnapshot:
        """Read without side effects. Preserve values and mask even when invalid.

        Events are a ring tail covering at least the last two seconds, each
        [seq, mono_ns, channel_index, value], with strictly increasing seq.
        Gaps are cumulative {from_ns, to_ns, reason} records. Open gaps have
        to_ns=None; reasons are syn_dropped, device_lost, and not_synced.
        Device info is constant: bustype, vendor, product, version, name, uniq,
        absinfo, contract, and available_channels.
        """
        ...

    def close(self) -> None: ...


@runtime_checkable
class CollectionBackend(Protocol):
    name: str
    timestep_s: float
    timestep_source: str
    solver_record: dict
    motion: object | None

    def reset(self) -> None: ...
    def apply(self, commands: object) -> None: ...
    def step(self, dt: float) -> None: ...
    def observe(self) -> StepObservation: ...
    def contact_force(self, side: str, robot_link: str, obj: str, obj_link: str | None = None) -> np.ndarray: ...
    def set_object_state(self, name: str, pose, twist=None) -> None: ...
    def snapshot_motion_state(self) -> dict: ...
    def restore_motion_state(self, state: dict) -> None: ...
    def close(self) -> None: ...
    def physics_readback(self) -> dict: ...


class FakeBackend:
    """Stores supplied observations/commands; step only advances the fake clock.

    Default robot arrays retain the existing bimanual SI/world xyz-wxyz shapes.
    No joint integration, mapping, contact, rendering, or hardware is performed.
    """

    name = "fake"
    timestep_s = 0.001
    timestep_source = "fake"

    def physics_readback(self):
        return dict(schema='dexstation.physics-readback.v1', backend=self.name,
            status='unknown', source='backend declaration: non-physical fake',
            reason='No native physics exists; no physical parameter values are inferred.')

    def __init__(self, observation: StepObservation | None = None):
        if observation is None:
            pose = np.array([0., 0., 0., 1., 0., 0., 0.])
            observation = StepObservation(RobotObservation(
                0., 0, np.zeros((2, 21)), np.zeros((2, 7)),
                np.tile(pose, (2, 1)), np.tile(pose, (2, 5, 1)), False,
            ), {}, {})
        self._initial = deepcopy(observation)
        self.solver_record: dict = {}
        self.motion = None
        self.closed = False
        self.reset()

    def reset(self) -> None:
        self._observation = deepcopy(self._initial)
        self.commands = None
        self.object_twists: dict = {}

    def apply(self, commands: object) -> None:
        self.commands = deepcopy(commands)

    def step(self, dt: float) -> None:
        self._observation.robot.sim_time_s += dt

    def observe(self) -> StepObservation:
        return deepcopy(self._observation)

    def contact_force(self, side: str, robot_link: str, obj: str, obj_link: str | None = None) -> np.ndarray:
        return np.zeros(3)

    def set_object_state(self, name: str, pose, twist=None) -> None:
        self._observation.object_poses[name] = list(deepcopy(pose))
        self.object_twists[name] = deepcopy(twist)

    def snapshot_motion_state(self) -> dict:
        return deepcopy({
            "workbench": {"robot": self._observation.robot, "commands": self.commands},
            "task": {"channels": self._observation.task, "object_poses": self._observation.object_poses,
                     "object_twists": self.object_twists},
        })

    def restore_motion_state(self, state: dict) -> None:
        state = deepcopy(state)
        self._observation = StepObservation(state["workbench"]["robot"], state["task"]["channels"],
                                            state["task"]["object_poses"])
        self.commands = state["workbench"]["commands"]
        self.object_twists = state["task"]["object_twists"]

    def close(self) -> None:
        self.closed = True
