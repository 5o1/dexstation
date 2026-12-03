"""Asset-derived control geometry, switch points and static restoring laws."""

from dataclasses import dataclass
from functools import cache
import json
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

from derive_autopilot_controls import derive
from dexstation.model.kinematics import SerialChain, _rotation
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import load_asset


# Ruling 3 specifies micrometer separation from each control's on position.
SWITCH_INSET_M = 0.000001


@dataclass(frozen=True)
class Button:
    link: str
    channel: str
    joint: str
    point: np.ndarray
    push: np.ndarray
    full: float
    switch: float
    sign: int = 1


class ControlAsset:
    def __init__(self, directory, declarations, profile):
        from xbox_gamepad_physics.robotwin.snap import packaged_snap_record, snap_laws

        directory = Path(directory)
        self.urdf = directory / "mobility.urdf"
        self.xml = ET.parse(self.urdf)
        self.joints = {j.get("name"): j for j in self.xml.findall("joint")}
        manifest = json.loads((directory / "manifest.json").read_text())
        self.drives = {row["name"]: SimpleNamespace(**row) for row in manifest["joint_dynamics"]}
        self.click_preload = manifest["backend_options"]["robotwin"]["stick_click_preload"]["generalized_preload_n"]
        self.legacy = load_asset("xbox_one_s_controls.json")
        self.derived = derive(directory)
        self.geometry = self.derived["controls"]
        self.axes = self.derived["signal_axes"]
        self.thresholds = declarations["contact_thresholds"]
        self.available = set(declarations["available_channels"])
        self.trigger_switch = profile["trigger_press_point"]["value"]
        self.limits = {
            name: tuple(float(j.find("limit").get(key)) for key in ("lower", "upper"))
            for name, j in self.joints.items() if j.find("limit") is not None
        }
        self.laws = {law.joint: law for law in snap_laws(packaged_snap_record(), self.limits, self.drives)}
        self.chains = {}
        self.buttons = self._buttons(directory)
        self.sticks = {self.geometry[key]["link"] for key in ("ls", "rs")}

    def _buttons(self, directory):
        from hand_collision_meshes import load_obj

        entries = {**self.geometry}
        for control, channel in (("view", "back"), ("guide", "guide"), ("menu", "start")):
            joint = control + "_press"
            spec = SerialChain(self.urdf, control).joints[-1]
            axis = spec["axis"]
            vertices = load_obj(Path(directory) / "collision/sdf" / f"{control}_0.obj").reshape(-1, 3)
            axial = vertices @ axis
            point = vertices[axial == axial.min()].mean(axis=0) + spec["origin"][:3, 3]
            entries[control] = dict(kind="button", link=control, joint=joint, point=point, push=axis, channel=channel)
        buttons = {}
        for name, row in entries.items():
            if row["kind"] == "stick" or name in {"l3", "r3"} or row["channel"] not in self.available:
                continue
            joint, channel, kind = row["joint"], row["channel"], row["kind"]
            limit = self.limits[joint][1]
            sign = -1 if name in {"dpad_up", "dpad_left"} else 1
            ratio = self.trigger_switch if kind == "trigger" else self.thresholds[channel]
            buttons[name] = Button(row["link"], channel, joint, np.asarray(row["point"], float),
                                   np.asarray(row["push"], float), limit, ratio * limit, sign)
            self.chains[row["link"]] = SerialChain(self.urdf, row["link"])
        return buttons

    def changes(self):
        """Return 0.4.3-to-0.6.0 geometry deltas in mm or degrees."""
        log = {}
        for name, new in self.geometry.items():
            old = self.legacy["controls"][name]
            changes = {}
            for key in sorted(old.keys() & new.keys()):
                a, b = old[key], new[key]
                if key in {"push", "axis", "x_axis", "y_axis"}:
                    delta = math.degrees(math.atan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b)))
                elif isinstance(a, str) or isinstance(a, list) and isinstance(a[0], str):
                    if a != b:
                        changes[key] = (a, b)
                    continue
                elif key.endswith("_rad"):
                    delta = math.degrees(float(a - b))
                else:
                    delta = 1000 * np.linalg.norm(np.asarray(a) - b)
                changes[key] = float(delta)
            log[name] = changes
        return log

    def rotary(self, button):
        return self.joints[button.joint].get("type") == "revolute"

    @cache
    def joint_geometry(self, joint):
        node = self.joints[joint]
        axis = np.fromstring(node.find("axis").get("xyz"), sep=" ")
        chain = SerialChain(self.urdf, node.find("child").get("link"))
        origin = chain.forward([0.0] * len(chain.active))[0]
        return origin[:3, 3], origin[:3, :3] @ (axis / np.linalg.norm(axis))

    def lever(self, button, point=None):
        pivot, axis = self.joint_geometry(button.joint)
        point = button.point if point is None else point
        return float(np.linalg.norm(np.cross(axis, point - pivot)))

    def fixed_check(self, button):
        inset = SWITCH_INSET_M / self.lever(button) if self.rotary(button) else SWITCH_INSET_M
        return {button.joint: (button.switch - inset) * button.sign}

    def position(self, button, q, rest_point=None):
        """Target material point at positive travel q, expressed in the gamepad frame."""
        rest_point = button.point if rest_point is None else rest_point
        if not self.rotary(button):
            return rest_point + q * button.push
        pivot, axis = self.joint_geometry(button.joint)
        return pivot + _rotation(axis, button.sign * q) @ (rest_point - pivot)

    def force(self, button, q, gravity, *, contacted_point=None, push=None, released_at_peak=False):
        """Static force at the specified actual lever and push direction."""
        push = button.push if push is None else push
        law = self.laws.get(button.joint)
        if law is None:
            drive = self.drives[button.joint]
            effort = min(drive.force_limit, drive.stiffness * (q - drive.target))
        elif q < law.q_p or released_at_peak:
            effort = law.k_released * (q - law.target_released)
        else:
            effort = law.k_pressed * (q - law.target_pressed)
        if not self.rotary(button):
            return effort
        pivot, axis = self.joint_geometry(button.joint)
        signed_axis = button.sign * axis
        at = self.position(button, q) if contacted_point is None else contacted_point
        lever = float(np.cross(signed_axis, at - pivot) @ push)
        if lever <= 0:
            raise ValueError(f"force has a nonpositive effective lever at {button.channel}")
        inertial = self.xml.find(f"link[@name='{button.link}']/inertial")
        com = np.fromstring(inertial.find("origin").get("xyz"), sep=" ")
        mass = float(inertial.find("mass").get("value"))
        lever_com = _rotation(axis, q * button.sign) @ com
        gravity_effort = float(np.cross(signed_axis, lever_com) @ (mass * gravity))
        return (effort - gravity_effort) / lever

    def fixed_control_geometries(self, scene_geometry, target=None):
        controls = self.buttons
        single = {
            name: scene_geometry.control(button.link, self.fixed_check(button))
            for name, button in controls.items() if name != target
        }
        # The caller activates the simultaneous rocker checks if the hand
        # can touch the rocker away from the intended push.
        paired = {}
        for vertical in ("dpad_up", "dpad_down"):
            for horizontal in ("dpad_left", "dpad_right"):
                if target in (vertical, horizontal):
                    continue
                v, h = controls[vertical], controls[horizontal]
                key = vertical + "+" + horizontal
                paired[key] = scene_geometry.control(v.link, self.fixed_check(v) | self.fixed_check(h))
        return single, paired
