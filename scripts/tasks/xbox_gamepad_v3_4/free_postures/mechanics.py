"""Ruling 1 static force models and command references."""

from dataclasses import dataclass
from functools import lru_cache
import math

import numpy as np
from scipy.optimize import brentq

from dexstation.model.kinematics import Chain, SerialChain, _rotation
from dexstation.model.mechanics import arm_stiffness
from model import State, cartesian_compliance, command_depth, parse_state, switch_reserve


CONE_RESERVE_DEG = 0.05


@dataclass(frozen=True)
class ContactState:
    force: np.ndarray
    point: np.ndarray
    control_coordinates: dict


@dataclass(frozen=True)
class ButtonLoad:
    phi: float
    switch_depth: float
    stop_depth: float
    stop_coordinate: float
    peak_force: float
    effort: object
    rest_point: np.ndarray


class Mechanics:
    def __init__(self, geometry, controls, profile, side, hand_gain, friction):
        self.world, self.controls = geometry, controls
        self.profile, self.side = profile, side
        self.arm, self.hand = geometry.arms[side], geometry.hands[side]
        self.arm_k = np.asarray(arm_stiffness(geometry.spec, side)["values"])
        self.hand_k = np.array(hand_gain, float)
        self.pad_rotation = geometry.pad[:3, :3]
        self.pad_translation = geometry.pad[:3, 3]
        self.gravity = self.pad_rotation.T @ np.array([0, 0, -9.81])
        self.mu = float(friction)
        self.cone_limit_deg = math.degrees(math.atan(self.mu)) - CONE_RESERVE_DEG
        self.cosine = math.cos(math.radians(self.cone_limit_deg))

    @lru_cache(maxsize=256)
    def cone_push(self, state, style):
        """The asset direction at the switch, shared by all three FK checks."""
        asset = self.controls.geometry[state.control]
        push = np.asarray(asset["push"], float)
        if asset["kind"] == "trigger":
            button = self.controls.buttons[state.control]
            _, axis = self.controls.joint_geometry(button.joint)
            push = _rotation(axis, button.sign * button.switch) @ push
        elif style is not None:
            coordinates, direction, _, _ = self.stick_coordinates(state)
            chain = self.world.pad_chains[asset["link"]]
            neutral = chain.forward([0.0] * len(chain.active))[0][:3, :3]
            tilt = chain.forward([coordinates.get(n, 0.0) for n in chain.active])[0][:3, :3]
            if style == "rim":
                push = np.r_[direction, 0.0]
            push = tilt @ neutral.T @ push
        return self.pad_rotation @ (push / np.linalg.norm(push))

    def world_point(self, point):
        return self.pad_rotation @ point + self.pad_translation

    def jacobians(self, arm_q, finger, finger_q, local, palm):
        chain = self.hand.fingers[finger]
        point, distal, motion = chain.point(finger_q, palm, local)
        _, arm_motion = self.arm.chain.frames(arm_q, self.arm.base)
        arm, _ = Chain.jacobian(arm_motion, point, None, len(arm_q))
        finger_j, _ = Chain.jacobian(motion, point, None, len(finger_q))
        c_arm = cartesian_compliance(arm, self.arm_k)
        c_hand = cartesian_compliance(finger_j, np.broadcast_to(self.hand_k, len(finger_q)))
        return point, distal, arm, finger_j, c_arm, c_hand

    def button_reference(self, state, rest, compliance, stop=None):
        button = self.controls.buttons[state.control]
        is_trigger = self.controls.geometry[state.control]["kind"] == "trigger"
        stop = button.full if stop is None else min(button.full, stop)
        stopped = self.controls.position(button, stop, rest)
        switch = self.controls.position(button, button.switch, rest)
        push = button.push
        if is_trigger:
            pivot, axis = self.controls.joint_geometry(button.joint)
            push = np.cross(axis, stopped - pivot)
            push /= np.linalg.norm(push)
        world_push = self.pad_rotation @ push
        phi = float(world_push @ compliance @ world_push)
        dswitch = float((switch - rest) @ push)
        dstopped = float((stopped - rest) @ push)

        def effort(q, peak=False):
            point = self.controls.position(button, q, rest)
            return self.controls.force(button, q, self.gravity, contacted_point=point,
                                       push=push, released_at_peak=peak)

        effort_stop = effort(stop)
        load_break = self.controls.laws.get(button.joint)
        fs = effort(button.switch)
        if load_break is not None and load_break.q_p <= button.switch:
            fs = max(fs, effort(load_break.q_p, peak=True))
        command = command_depth(dstopped, dswitch, effort_stop, fs, phi)
        target = self.world_point(stopped) + (command - dstopped) * world_push
        return target, world_push, ButtonLoad(phi, dswitch, dstopped, stop, fs, effort, rest)

    def button_equilibrium(self, state, q_data, target_data):
        point, _, _, _, _, _ = q_data
        command, push, data = target_data
        phi, dswitch, fs = data.phi, data.switch_depth, data.peak_force
        stop, effort, rest = data.stop_coordinate, data.effort, data.rest_point
        button = self.controls.buttons[state.control]
        actual = float((point - self.world_point(rest)) @ push)

        def balance(q):
            moved = self.controls.position(button, q, rest)
            return float((point - self.world_point(moved)) @ push) - phi * effort(q)

        achieved_force, achieved_travel = switch_reserve(actual, dswitch, fs, phi)
        reference_depth = float((command - self.world_point(rest)) @ push)
        force_reserve, travel_reserve = switch_reserve(reference_depth, dswitch, fs, phi)
        stopped = balance(stop)
        barrier, peak = self.button_barrier(state, point, target_data)
        if stopped >= 0 and barrier >= 0:
            amount = stop
        else:
            # An undershoot before snap can settle on the released branch.
            # In every case retain the physical equilibrium, even on a miss.
            def from_rest(q):
                p = self.world_point(self.controls.position(button, q, rest))
                f = effort(q, peak=True) if peak is not None and q <= peak else effort(q)
                return float((point - p) @ push) - phi * f

            if peak is not None and (stop < peak or from_rest(peak) < 0):
                lo, hi = 0.0, min(peak, stop)
                equation = from_rest
            else:
                lo, hi = peak or 0.0, stop
                equation = balance
            if equation(lo) <= 0:
                amount = lo
            elif equation(hi) >= 0:
                amount = hi
            else:
                amount = brentq(equation, lo, hi)
        contact = self.world_point(self.controls.position(button, amount, rest))
        equilibrium_depth = float((contact - self.world_point(rest)) @ push)
        load = max(0, (reference_depth - equilibrium_depth) / phi)
        loaded = ContactState(load * push, contact,
                              {button.joint: amount * button.sign})
        lever = self.controls.lever(button, rest) if self.controls.rotary(button) else None
        note = dict(required_switch_force_n=fs, lever_m=lever, compliance_m_per_n=phi,
                    equilibrium_travel=amount / button.full, equilibrium_force_n=load,
                    command_depth_mm=1000 * reference_depth, achieved_reference_depth_mm=1000 * actual,
                    s_block=stop, s_switch=button.switch,
                    displacement_unit="rad" if self.controls.rotary(button) else "m",
                    switch_force_reserve_n=force_reserve, switch_travel_reserve_mm=travel_reserve * 1000,
                    achieved_force_reserve_n=achieved_force, achieved_travel_reserve_mm=achieved_travel * 1000)
        note["achieved_switch_barrier_margin_mm"] = barrier * 1000
        return loaded, note, barrier >= 0 and amount >= button.switch and stop >= button.switch

    def button_barrier(self, state, point, target_data):
        _, push, data = target_data
        phi, effort, rest = data.phi, data.effort, data.rest_point
        button = self.controls.buttons[state.control]
        switch = self.world_point(self.controls.position(button, button.switch, rest))
        barrier = float((point - switch) @ push) - phi * effort(button.switch)
        snap = self.controls.laws.get(button.joint)
        peak = None
        if snap is not None and snap.q_p <= button.switch:
            peak = snap.q_p
            at_peak = self.world_point(self.controls.position(button, peak, rest))
            peak_barrier = float((point - at_peak) @ push) - phi * effort(peak, peak=True)
            barrier = min(barrier, peak_barrier)
        return barrier, peak

    def stick_coordinates(self, state):
        """Map scorer angles to native normalized joint outputs and the shaft cone."""
        deg, requested = parse_state(state.control, state.label, self.profile)
        theta = math.radians(deg)
        direction = dict(x=math.cos(theta), y=math.sin(theta))
        geometry = self.controls.geometry[state.control]
        joints = geometry["joints"]
        cone = geometry["tilt_limit_rad"]
        q = np.asarray([direction[n[-1]] * self.controls.limits[n][1] for n in joints])
        # The tip axis after the two serial orthogonal gimbals has z
        # projection cos(qx)*cos(qy). The native D6 cone bounds this tilt.
        def axial(radius):
            return np.prod(np.cos(radius * q)) - math.cos(cone)

        radius = requested
        if axial(radius) < -np.finfo(float).eps:
            radius = brentq(axial, 0, requested)
        tolerance = self.profile["stick_bands"]["value"]["demo"][2]
        if abs(radius - requested) > tolerance:
            raise ValueError("radius at the asset's shaft cone stop lies outside the scoring band")
        plane_axes = self.controls.axes[state.control]
        prefix = geometry["channels"][0].rsplit("_", 1)[0] + "_"
        planar = np.array([direction[plane_axes[axis][0][len(prefix):]] * plane_axes[axis][1]
                           for axis in ("x", "y")])
        return dict(zip(joints, radius * q, strict=True)), planar, radius, deg

    @lru_cache(maxsize=1024)
    def _stick_load(self, state, style, physical_radius=None):
        coordinates, direction, radius, deg = self.stick_coordinates(state)
        control = self.controls.geometry[state.control]
        gimbal = SerialChain(self.world.urdf, control["link"])
        pivot = np.asarray(control["pivot"])
        push = np.r_[direction, 0.0]
        rest = np.array(control["point"])
        if style == "rim":
            rest[:2] = pivot[:2] - control["cap_radius_m"] * direction
            rest[2] = np.mean(control["cap_side_z"])
        requested_coordinates = np.array(list(coordinates.values()))
        if physical_radius is not None:
            coordinates = {n: q * physical_radius / radius for n, q in coordinates.items()}
            radius = physical_radius
        base = gimbal.forward([0] * len(gimbal.active))[0]
        moved = gimbal.forward([coordinates.get(n, 0) for n in gimbal.active])[0]
        local_point = base[:3, :3].T @ (rest - base[:3, 3])
        contact = moved[:3, :3] @ local_point + moved[:3, 3]
        axial = -(moved[:3, :3] @ np.array([0, 0, 1.0]))
        lat = self.pad_rotation @ push
        vertical = self.pad_rotation @ axial
        lever = float(contact[2] - pivot[2])
        if lever <= 0:
            raise ValueError("stick contact lies below the pivot")
        torque = np.array([self.controls.drives[n].stiffness * coordinates[n] for n in coordinates])
        torque += self._stick_gravity(gimbal, coordinates)
        unit = requested_coordinates / np.linalg.norm(requested_coordinates)
        required = max(0, float(torque @ unit) / lever)
        axial_force = required / self.mu if style == "dish" else 0.0
        force = required * lat + axial_force * vertical
        return coordinates, contact, rest, lat, vertical, force, lever, required, axial_force, radius, deg

    def stick_reference(self, state, style, compliance):
        coordinates, contact, rest, lat, vertical, force, lever, required, axial_force, radius, deg = self._stick_load(state, style)
        phi = float(lat @ compliance @ lat)
        # Convert lateral compliance displacement to angular lead about
        # the actual cap height, then map it back to the lateral reference.
        lead_angle = phi * required / lever
        # Invert the same compliance map used by balance(). Lateral and
        # axial directions are not orthogonal on a tilted cap, and the
        # arm/hand compliance couples them even on an untilted cap.
        reference = self.world_point(contact) + compliance @ force
        target_direction = vertical if style == "dish" else lat
        hold = ContactState(force, self.world_point(contact), coordinates)
        landed = self.world_point(rest)
        note = dict(style=style, required_switch_force_n=required, axial_preload_n=axial_force, lever_m=lever,
                    compliance_m_per_n=phi, equilibrium_radius=radius, equilibrium_direction_deg=deg,
                    reference_tilt_lead_rad=lead_angle)
        return reference, target_direction, hold, landed, note

    def stick_equilibrium(self, state, style, point, compliance):
        deg, requested = parse_state(state.control, state.label, self.profile)
        _, _, stop, _ = self.stick_coordinates(State(state.control, f"tilt:{deg}:1.0"))

        def balance(radius):
            _, contact, _, lat, normal, _, _, required, _, _, _ = self._stick_load(state, style, radius)
            movement = point - self.world_point(contact)
            axial = 0.0
            if style == "dish":
                axial = max(0.0, float(normal @ (movement - compliance @ (required * lat))
                                       / (normal @ compliance @ normal)))
            force = required * lat + axial * normal
            return float(lat @ (movement - compliance @ force)), force, axial

        if balance(0)[0] <= 0:
            radius = 0.0
        elif balance(stop)[0] >= 0:
            radius = stop
        else:
            radius = brentq(lambda v: balance(v)[0], 0.0, stop)
        coordinates, contact, _, lat, normal, _, lever, required, _, _, _ = self._stick_load(state, style, radius)
        _, force, axial = balance(radius)
        _, aim, _, aim_lat, aim_normal, _, _, aim_required, _, aim_radius, _ = self._stick_load(state, style)
        aim_delta = point - self.world_point(aim)
        aim_axial = 0.0 if style == "rim" else max(0.0, float(
            aim_normal @ (aim_delta - compliance @ (aim_required * aim_lat)) / (aim_normal @ compliance @ aim_normal)
        ))
        aim_available = float(aim_lat @ (aim_delta - compliance @ (aim_axial * aim_normal))
                              / (aim_lat @ compliance @ aim_lat))
        coordinates = dict(coordinates)
        click_name = self.controls.geometry[state.control[0] + "3"]["joint"]
        preload = -self.controls.click_preload[click_name]
        if style == "dish" and axial > preload:
            click = min((axial - preload) / self.controls.drives[click_name].stiffness,
                        self.controls.limits[click_name][1])
            coordinates[click_name] = click
            contact = contact + click * (self.pad_rotation.T @ normal)
        tolerance = self.profile["stick_bands"]["value"]["demo"][2]
        margin = self.mu * axial - required if style == "dish" else 0.0
        phi = float(lat @ compliance @ lat)
        success = abs(radius - requested) <= tolerance and margin >= 0
        note = dict(style=style, equilibrium_radius=radius, equilibrium_direction_deg=deg,
                    equilibrium_axial_force_n=axial, click_preload_n=preload, friction_reserve_n=margin,
                    lever_m=lever, compliance_m_per_n=phi, required_switch_force_n=required,
                    target_radius=aim_radius, reachable_radius=stop, target_required_lateral_n=aim_required,
                    target_available_lateral_n=aim_available,
                    equilibrium_required_axial_n=required / self.mu if style == "dish" else 0.0)
        return ContactState(force, self.world_point(contact), coordinates), note, success

    def _stick_gravity(self, chain, coordinates):
        """Project the URDF's moving masses onto the sequential gimbal axes."""
        poses = chain.link_poses([coordinates.get(n, 0.0) for n in chain.active])
        result = []
        for j, reference in enumerate(chain.joints):
            if reference["name"] not in coordinates:
                continue
            frame = poses[reference["child"]][0]
            axis = frame[:3, :3] @ reference["axis"]
            applied = 0
            for downstream in chain.joints[j:]:
                name = downstream["child"]
                inertial = self.controls.xml.find(f"link[@name='{name}']/inertial")
                if inertial is None:
                    continue
                center = np.fromstring(inertial.find("origin").get("xyz"), sep=" ")
                mass = float(inertial.find("mass").get("value"))
                pose = poses[name][0]
                p = pose[:3, :3] @ center + pose[:3, 3] - frame[:3, 3]
                applied += float(np.cross(axis, p) @ (mass * self.gravity))
            result.append(-applied)
        return result
