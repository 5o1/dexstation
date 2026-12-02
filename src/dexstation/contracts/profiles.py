"""Profile value types and the empty-task contract."""

from dexstation.contracts.versions import TASK_SCHEMA
from dataclasses import dataclass
from pathlib import Path

DEFAULT_SCENE_VARIANT = "full"
DEBUG_SCENE_VARIANTS = ("free-space",)

# Same JSON value as examples/empty.json (§4.5.1). No mutable default arguments.
EMPTY_TASK = {
    "schema": TASK_SCHEMA, "id": "empty", "version": "1.0",
    "title": "Empty table", "workbenches": [],
    "backends": {"sapien": {}, "mjcf_export": {}},
    "objects": [], "fixtures": [], "observations": [], "sources": [],
    "cells": [], "actions": {}, "evaluation": None, "keep_out": [],
    "real_robot": {"twin_objects": "none"},
    "auxiliary_cameras": [{
        "id": "table", "record": False, "fps": 30, "object": None,
        "position": [0.55, 0.6202, 2.6], "target": [0.55, 0.6202, 0.767],
        "up": [1, 0, 0], "fit_render_meshes": False, "framing_margin": 1.12, "atlas_slot": 4,
    }],
}


@dataclass(frozen=True)
class ChannelSpec:
    name: str
    kind: str
    shape: tuple[int, ...]
    dtype: str
    unit: str
    object: str | None


@dataclass(frozen=True)
class ObjectSpec:
    """Task body; collision contains only robots/environment/objects booleans.

    Geometry owns collision_mesh (sdf/coacd). For articulations, extra may
    contain initial_joint_positions in radians; omission means URDF zero.
    Static task bodies are also projected into WorkcellSpec.fixtures during
    the transition. Backends must create each named body only once.
    """
    name: str
    type: str
    geometry: dict
    inertial: dict
    material: dict
    initial_pose_world: tuple[float, ...]
    randomize: dict | None
    collision: dict
    extra: dict


@dataclass(frozen=True)
class CameraPair:
    name: str
    real: dict | None
    sim: dict | None
    record: bool
    fps: int


@dataclass(frozen=True)
class RuntimeScene:
    # The composed scene carries an implementation-owned spec by reference.
    spec: "WorkcellSpec"
    workbench: dict
    task: dict
    objects: tuple[ObjectSpec, ...]
    channels: tuple[ChannelSpec, ...]
    cameras: tuple[CameraPair, ...]
    cells: tuple[dict, ...]
    actions: dict
    limits_path: Path
    takeover_path: Path
    calibration: dict
    identity: dict
    frozen: dict

    @property
    def camera_pairs(self):
        """Physical and calibrated virtual cameras from both profile layers."""
        return (*self.cameras, *(CameraPair(**camera) for camera in self.task.get('cameras', ())))

    @property
    def camera_catalog(self):
        """Include operator views alongside the calibrated recording cameras."""
        return camera_catalog(self.workbench, self.task, self.frozen.get("workbench_camera_owners"))



def camera_catalog(workbench, task, owners=None):
    """Camera declarations shared by composition, inventory and pane selection."""
    manifest = workbench.get('manifest', {})
    owners = owners or {}
    return (
        *(dict(camera, owner='workbench', owner_id=owners.get(camera['name'], manifest.get('name')))
          for camera in workbench.get('cameras', ())),
        *(dict(camera, owner='task', owner_id=task['id']) for camera in task.get('cameras', [])),
        *(dict(name=camera['id'], real=None, sim=None, auxiliary=camera,
               record=camera['record'], fps=camera['fps'], owner='task', owner_id=task['id'])
          for camera in sorted(task.get('auxiliary_cameras', []), key=lambda camera: camera['atlas_slot'])),
    )



def primary_camera_name(names):
    """Prefer the standard main camera, then a declared calibrated view."""
    names = tuple(names)
    return 'camera_3' if 'camera_3' in names else next(iter(names), 'table')


def recorded_cameras(catalog):
    """Simulated episode views selected by workbench and task declarations."""
    return tuple(camera for camera in catalog
                 if camera['record'] and (camera['sim'] or camera.get('auxiliary')))
