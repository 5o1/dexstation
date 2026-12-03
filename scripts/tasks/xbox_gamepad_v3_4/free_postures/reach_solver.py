"""Finger option solves, continuous reach rows, and exact entry verification."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import least_squares

from finger_ik import solve_point
from dexstation.model.kinematics import Chain
from charts import distal_charts, trigger_face
from mechanics import Mechanics
from model import stroke_stop
from solve_autopilot_poses import MIDLINE_M
from verify import PathVerifier, StaticFalsePress
from verify_geometry import minimum_clearance


REST_BODY_MARGIN_M = 0.001  # Ruling 20, with the smaller static residual confirmed in Ruling 21.
LT_LOADED_FOREIGN_MARGIN_M = 0.0004  # Ruling 22, two native contact offsets.


@dataclass(frozen=True)
class Option:
    finger: str
    chart: int
    stick_style: str | None


@dataclass
class Reach:
    state: object
    option: Option
    variables: np.ndarray
    local: np.ndarray
    normal: np.ndarray
    ik_error: float
    cone_loss: float
    trigger_inset: float
    control_point: np.ndarray | None = None
    stop_coordinate: float | None = None


@dataclass
class LoadedButtonTrial:
    coordinate: float
    arm_q: np.ndarray
    finger_q: np.ndarray
    command_q: np.ndarray
    reference: tuple
    ik_error_m: float
    clearance_m: float
    binding: tuple

    @property
    def ik_reachable(self):
        return self.ik_error_m <= 0.0005

    @property
    def reachable(self):
        return self.ik_reachable and self.clearance_m >= 0.0


class ReachModel:
    def __init__(self, geometry, controls, profile, side, hand_gain, friction):
        self.geometry, self.controls, self.side = geometry, controls, side
        self.profile = profile
        self.charts = distal_charts(geometry, side)
        self.trigger_faces = {code: trigger_face(geometry, controls, code) for code in ("lt", "rt")}
        self.force = Mechanics(geometry, controls, profile, side, hand_gain, friction)
        self.verify = PathVerifier(geometry, controls, side)
        self.false_press = StaticFalsePress(geometry, controls)
        self.arm, self.hand = geometry.arms[side], geometry.hands[side]

    def options(self, state):
        styles = ("dish", "rim") if state.control in ("ls", "rs") else (None,)
        for finger, charts in self.charts.items():
            for index in range(len(charts)):
                for style in styles:
                    yield Option(finger, index, style)

    def bounds(self, option, control):
        chain = self.hand.fingers[option.finger]
        bounds = (chain.lower, chain.upper)
        if control in self.trigger_faces:
            face = self.trigger_faces[control]
            coordinate = (face.chart.triangles.reshape(-1, 3) - face.origin) @ face.basis * 1000
            return tuple(np.r_[q, edge] for q, edge in zip(bounds, (coordinate.min(0), coordinate.max(0))))
        return bounds

    def reference(self, arm_q, state, option, variables, local, palm, *, stop=None, control_point=None):
        finger = option.finger
        count = len(self.hand.fingers[finger].active)
        q = variables[:count]
        j = self.force.jacobians(arm_q, finger, q, local, palm)
        compliance = j[-2] + j[-1]
        if option.stick_style:
            ref = self.force.stick_reference(state, option.stick_style, compliance)
            return j, ref, math.inf
        rest = self.controls.buttons[state.control].point if control_point is None else control_point
        inset = math.inf
        if state.control in self.trigger_faces:
            trigger = self.trigger_faces[state.control]
            rest = trigger.point(variables[count:] / 1000)
            inset = trigger.inset(rest)
        return j, self.force.button_reference(state, rest, compliance, stop), inset

    def observe(self, arm_q, state, option, variables, palm=None, facet=None, control_point=None, stop=None):
        if palm is None:
            palm = self.arm.hand_pose(arm_q)
        chart = self.charts[option.finger][option.chart] if facet is None else facet
        j, reference, inset = self.reference(arm_q, state, option, variables, chart.seed, palm,
                                             control_point=control_point, stop=stop)
        # Project the requested material point onto the chosen continuous chart.
        distal = j[1]
        local, normal = chart.closest(distal[:3, :3].T @ (reference[0] - distal[:3, 3]))
        j, reference, inset = self.reference(arm_q, state, option, variables, local, palm,
                                             control_point=control_point, stop=stop)
        away = self.force.cosine - (distal[:3, :3] @ normal) @ self.force.cone_push(state, option.stick_style)
        delta = j[0] - reference[0]
        return delta, float(away), inset, local, normal, j, reference

    def solve_option(self, arm_q, rest, state, option, *, initial=None, evaluations=35,
                     control_point=None, stop=None):
        lo, hi = self.bounds(option, state.control)
        if initial is None:
            chart = self.charts[option.finger][option.chart]
            variables = np.r_[rest[option.finger], np.zeros(len(lo) - len(rest[option.finger]))]
            variables = np.clip(variables, lo, hi)
            palm = self.arm.hand_pose(arm_q)
            _, reference, _ = self.reference(arm_q, state, option, variables, chart.seed, palm,
                                             control_point=control_point, stop=stop)
            k = len(rest[option.finger])
            initial_q = solve_point(self.hand.fingers[option.finger], variables[:k], palm,
                                    chart.seed, chart.closest(chart.seed)[1], reference[0],
                                    self.force.cone_push(state, option.stick_style),
                                    normal_cone_deg=self.force.cone_limit_deg,
                                    iterations=18).q
            initial = np.r_[initial_q, variables[k:]]
        palm = self.arm.hand_pose(arm_q)

        def residual(variables):
            displacement, normal, inset, _, _, j, reference = self.observe(
                arm_q, state, option, variables, palm, control_point=control_point, stop=stop
            )
            force = math.inf if option.stick_style else self.force.button_barrier(state, j[0], reference)[0]
            return np.r_[displacement, max(normal, 0) * 0.01, min(inset, 0), min(force, 0)] * 1000

        solve = least_squares(residual, np.clip(initial, lo, hi), bounds=(lo, hi), method="trf",
                              max_nfev=evaluations)
        error, normal, inset, local, n, *_ = self.observe(arm_q, state, option, solve.x, palm,
                                                          control_point=control_point, stop=stop)
        return Reach(state, option, solve.x, local, n, float(np.linalg.norm(error)), normal, inset,
                      control_point, stop)

    def loaded_button_trial(self, arm_q, rest, reach, rest_point, coordinate, *, stop=None,
                            midline=True, opposite=(), seed=None):
        """Solve the physical contact at one displacement, including stop reaction."""
        state, option = reach.state, reach.option
        finger = option.finger
        chain = self.hand.fingers[finger]
        cone_push = self.force.cone_push(state, option.stick_style)
        button = self.controls.buttons[state.control]
        loaded_finger = reach.variables[:len(chain.active)] if seed is None else seed
        loaded_arm = np.asarray(arm_q)
        local, normal = reach.local, reach.normal
        contact = self.force.world_point(self.controls.position(button, coordinate, rest_point))
        tested_stop = coordinate if stop is None else stop

        def contact_force(reference):
            target, push, load = reference
            # A trial along free travel carries the cap's spring load. The
            # extra reaction belongs to a confirmed stop under the command.
            force = load.effort(coordinate) if stop is None else float((target - contact) @ push) / load.phi
            return max(0, force) * push

        for _ in range(12):
            palm = self.arm.hand_pose(loaded_arm)
            j = self.force.jacobians(loaded_arm, finger, loaded_finger, local, palm)
            reference = self.force.button_reference(state, rest_point, j[-2] + j[-1], tested_stop)
            reaction = contact_force(reference)
            next_arm = arm_q - j[2].T @ reaction / self.force.arm_k
            next_finger = solve_point(
                chain, loaded_finger, self.arm.hand_pose(next_arm), local, normal, contact, cone_push,
                iterations=60, tolerance_m=1e-8, normal_cone_deg=self.force.cone_limit_deg,
            ).q
            change = max(np.max(np.abs(next_arm - loaded_arm)), np.max(np.abs(next_finger - loaded_finger)))
            loaded_arm, loaded_finger = next_arm, next_finger
            if change <= 1e-8:
                break
        palm = self.arm.hand_pose(loaded_arm)
        j = self.force.jacobians(loaded_arm, finger, loaded_finger, local, palm)
        reference = self.force.button_reference(state, rest_point, j[-2] + j[-1], tested_stop)
        reaction = contact_force(reference)
        command = loaded_finger + j[3].T @ reaction / self.force.hand_k
        ik_error = float(np.linalg.norm(j[0] - contact))
        hand = self.geometry.hand(self.side, dict(rest, **{finger: loaded_finger}), palm)
        arm = self.geometry.arm(self.side, loaded_arm)
        others = tuple(mesh for mesh in hand if not mesh.name.startswith(f"{finger}_distal:"))
        gap = minimum_clearance(hand + arm, self.verify.obstacles)
        target_gap = minimum_clearance(others + arm, self.geometry.control(
            button.link, {button.joint: button.sign * coordinate}
        ))
        measured = [gap, target_gap]
        if midline:
            from verify_geometry import Clearance
            measured.append(Clearance(self.geometry.midline(self.side, hand) - MIDLINE_M, "hand", "midline"))
        measured.extend(minimum_clearance(hand, shapes) for shapes in opposite)
        minimum = min(measured, key=lambda item: item.distance)
        return LoadedButtonTrial(coordinate, loaded_arm, loaded_finger, command, reference, ik_error,
                                 minimum.distance, (minimum.first, minimum.second))

    def unilateral_stop(self, arm_q, rest, reach, rest_point, *, midline=True, opposite=()):
        button = self.controls.buttons[reach.state.control]

        def trial(at, seed=None):
            return self.loaded_button_trial(arm_q, rest, reach, rest_point, at, midline=midline,
                                            opposite=opposite, seed=seed)

        lever = self.controls.lever(button, rest_point) if self.controls.rotary(button) else 1.0
        return stroke_stop(trial, button.switch, button.full, 1e-8 / lever)

    def project_command_cone(self, chain, q, palm, local, normal, push):
        """Recover a feasible command from an IK iterate just outside the cone."""
        for _ in range(8):
            point, frame, motion = chain.point(q, palm, local)
            axis = frame[:3, :3] @ normal
            cosine = float(axis @ push)
            if math.degrees(math.atan2(np.linalg.norm(np.cross(axis, push)), cosine)) <= self.force.cone_limit_deg:
                break
            _, derivative = Chain.jacobian(motion, point, axis, len(q))
            gradient = push @ derivative
            gradient = np.where(((q <= chain.lower) & (gradient < 0)) |
                                ((q >= chain.upper) & (gradient > 0)), 0.0, gradient)
            norm_squared = float(gradient @ gradient)
            if norm_squared == 0:
                break
            delta = (max(0.0, self.force.cosine - cosine) + 16 * np.finfo(float).eps) / norm_squared
            q = np.clip(q + delta * gradient, chain.lower, chain.upper)
        return q

    def rest_control_clearance(self, arm_q, rest):
        palm = self.arm.hand_pose(arm_q)
        return minimum_clearance(
            self.geometry.hand(self.side, rest, palm), self.verify.rest_control_meshes
        )

    def rest_body_clearance(self, arm_q, rest, opposite=()):
        palm = self.arm.hand_pose(arm_q)
        bodies = self.verify.rest_body_meshes + tuple(mesh for shapes in opposite for mesh in shapes)
        return minimum_clearance(self.geometry.hand(self.side, rest, palm), bodies)

    def nonintended_clearance(self, hand, finger, target_link, coordinates, opposite=()):
        fixed = self.verify.obstacles + tuple(
            mesh for link, meshes in self.geometry.rest_controls.items()
            if link not in ("controller_body", target_link) for mesh in meshes
        ) + tuple(mesh for shapes in opposite for mesh in shapes)
        other = tuple(m for m in hand if not m.name.startswith(f"{finger}_distal:"))
        return min(minimum_clearance(hand, fixed),
                   minimum_clearance(other, self.geometry.control(target_link, coordinates)),
                   key=lambda witness: witness.distance)

    def certify(self, arm_q, rest, reach, *, midline=True, opposite=(), control_point=None):
        rest_clearance = self.rest_body_clearance(arm_q, rest, opposite)
        if rest_clearance.distance < REST_BODY_MARGIN_M:
            return None, dict(reason="rest body clearance", rest_body_separation_mm=1000 * rest_clearance.distance,
                              binding_geometry=[rest_clearance.first, rest_clearance.second])
        option, state = reach.option, reach.state
        finger = option.finger
        chain = self.hand.fingers[finger]
        cone_push = self.force.cone_push(state, option.stick_style)
        palm = self.arm.hand_pose(arm_q)
        local, normal = reach.local, reach.normal
        q = reach.variables[:len(chain.active)]
        if control_point is None:
            control_point = reach.control_point
        jacobians, reference, inset = self.reference(arm_q, state, option, reach.variables, local, palm,
                                                      control_point=control_point)
        if inset < 0:
            return None, dict(reason="trigger inset", trigger_inset_mm=1000 * inset)
        if option.stick_style:
            _, push, planned, landing, plan_note = reference
            q = self.project_command_cone(chain, q, palm, local, normal, cone_push)
            jacobians = self.force.jacobians(arm_q, finger, q, local, palm)
            equilibrium, note, force_ok = self.force.stick_equilibrium(
                state, option.stick_style, jacobians[0], jacobians[-2] + jacobians[-1]
            )
            note["reference_tilt_lead_rad"] = plan_note["reference_tilt_lead_rad"]
            unq_coordinates = planned.control_coordinates
            unloaded_point = planned.point
            _, _, ja, jf, ca, _ = jacobians
            arm_loaded = arm_q - ja.T @ equilibrium.force / self.force.arm_k
            finger_loaded = q - jf.T @ equilibrium.force / self.force.hand_k
            depth_data = {}
        else:
            button = self.controls.buttons[state.control]
            rest_point = reference[2].rest_point
            stopped, blocked = self.unilateral_stop(
                arm_q, rest, reach, rest_point, midline=midline, opposite=opposite
            )
            units = "rad" if self.controls.rotary(button) else "m"
            probe = blocked if stopped is None else stopped
            d_cmd = probe.reference[2].stop_depth + float((
                probe.reference[0] - self.force.world_point(
                    self.controls.position(button, probe.reference[2].stop_coordinate, rest_point)
                )) @ probe.reference[1])
            depth_data = dict(s_block=None if stopped is None else stopped.coordinate, s_switch=button.switch,
                              displacement_unit=units, command_depth_mm=1000 * d_cmd,
                              loaded_clearance_mm=1000 * probe.clearance_m,
                              binding_geometry=list(blocked.binding),
                              blocking_ik_error_mm=1000 * blocked.ik_error_m,
                              control_contact_m=rest_point.tolist())
            if stopped is None or stopped.coordinate < button.switch:
                reason = "unreachable loaded stroke" if not blocked.ik_reachable else "unilateral stop before switch"
                return None, dict(reason=reason, **depth_data)
            # Solve again at the confirmed stop with the actual command's
            # reaction. The free-load stroke trial has no stop reaction.
            stopped = self.loaded_button_trial(arm_q, rest, reach, rest_point, stopped.coordinate,
                                               stop=stopped.coordinate, seed=stopped.finger_q,
                                               midline=midline, opposite=opposite)
            if not stopped.reachable:
                reason = "blocked under stop reaction" if stopped.ik_reachable else "unreachable under stop reaction"
                depth_data.update(loaded_clearance_mm=1000 * stopped.clearance_m,
                                  binding_geometry=list(stopped.binding), blocking_ik_error_mm=1000 * stopped.ik_error_m)
                return None, dict(reason=reason, **depth_data)
            reference = stopped.reference
            push = reference[1]
            command = solve_point(chain, stopped.command_q, palm, local, normal, reference[0], cone_push,
                                  iterations=100, tolerance_m=1e-8,
                                  normal_cone_deg=self.force.cone_limit_deg)
            q = self.project_command_cone(chain, command.q, palm, local, normal, cone_push)
            j_ref = self.force.jacobians(arm_q, finger, q, local, palm)
            equilibrium, note, force_ok = self.force.button_equilibrium(state, j_ref, reference)
            amount = equilibrium.control_coordinates[button.joint] * button.sign
            loaded = stopped
            if force_ok:
                seed = np.clip(q - j_ref[3].T @ equilibrium.force / self.force.hand_k, chain.lower, chain.upper)
                loaded = self.loaded_button_trial(arm_q, rest, reach, rest_point, amount, stop=stopped.coordinate,
                                                  midline=midline, opposite=opposite, seed=seed)
                if not loaded.reachable:
                    return None, dict(reason="loaded equilibrium geometry", force_note=note, **depth_data)
            arm_loaded, finger_loaded = loaded.arm_q, loaded.finger_q
            loaded_j = self.force.jacobians(arm_loaded, finger, finger_loaded, local, self.arm.hand_pose(arm_loaded))
            ca = loaded_j[-2]
            depth_data["command_depth_mm"] = note["command_depth_mm"]
            depth_data["loaded_clearance_mm"] = 1000 * loaded.clearance_m
            depth_data["finger_equilibrium_residual_rad"] = float(
                np.max(np.abs(q - loaded.command_q))
            )
            unloaded_point = self.force.world_point(self.controls.position(button, button.switch, rest_point))
            unq_coordinates = {button.joint: button.sign * button.switch}
            landing = None
        note.update(depth_data)
        if not force_ok:
            return None, dict(reason="static force equilibrium", **note)
        point, _, _ = chain.point(q, palm, local)
        error = float(np.linalg.norm(point - reference[0]))
        if error > 0.0005:
            return None, dict(reason="command reference IK", ik_error_mm=error * 1000, **note)
        if (np.any(q < chain.lower) or np.any(q > chain.upper) or np.any(arm_q < self.arm.lower)
                or np.any(arm_q > self.arm.upper) or np.any(finger_loaded < chain.lower)
                or np.any(finger_loaded > chain.upper)):
            return None, dict(reason="joint limit at loaded or commanded configuration", **note)
        loaded_palm = self.arm.hand_pose(arm_loaded)
        step = solve_point(chain, finger_loaded, palm, local, normal, unloaded_point, cone_push,
                           iterations=50, tolerance_m=0.00005,
                           normal_cone_deg=self.force.cone_limit_deg)
        if step.error_m > 0.0005:
            return None, dict(reason="unloaded switch IK", error_mm=step.error_m * 1000, **note)
        angles = {}
        for name, joint, base in (("command", q, palm), ("switch", step.q, palm),
                                  ("loaded", finger_loaded, loaded_palm)):
            _, frame, _ = chain.point(joint, base, local)
            direction = frame[:3, :3] @ normal
            angles[name] = math.degrees(math.atan2(np.linalg.norm(np.cross(direction, cone_push)),
                                                  direction @ cone_push))
        cone = dict(angles_deg=angles, maximum_deg=max(angles.values()), limit_deg=self.force.cone_limit_deg)
        if cone["maximum_deg"] > self.force.cone_limit_deg:
            return None, dict(reason="contact cone", contact_cone=cone, **note)
        note["palm_deflection_mm"] = float(np.linalg.norm(ca @ equilibrium.force) * 1000)
        reach_min = math.inf
        false_min = math.inf
        samples = {}
        for name, a, f, configuration in (
            ("loaded", arm_loaded, finger_loaded, equilibrium.control_coordinates),
            ("unloaded", arm_q, step.q, unq_coordinates),
        ):
            hand = self.geometry.hand(self.side, dict(rest, **{finger: f}), self.arm.hand_pose(a))
            others = tuple(m for m in hand if not m.name.startswith(f"{finger}_distal:"))
            arm_mesh = self.geometry.arm(self.side, a)
            target_link = self.controls.geometry[state.control]["link"]
            if state.control == "lt" and name == "loaded":
                foreign = self.nonintended_clearance(hand, finger, target_link, configuration, opposite)
                if foreign.distance < LT_LOADED_FOREIGN_MARGIN_M:
                    return None, dict(reason="LT loaded non-intended separation",
                                      clearance_mm=1000 * foreign.distance,
                                      binding_geometry=[foreign.first, foreign.second], force_note=note)
            solid = minimum_clearance(hand + arm_mesh, self.verify.obstacles)
            target = minimum_clearance(others + arm_mesh, self.geometry.control(target_link, configuration))
            margin = min(solid.distance, target.distance)
            if midline:
                margin = min(margin, self.geometry.midline(self.side, hand) - MIDLINE_M)
            if opposite:
                margin = min(margin, *(minimum_clearance(hand, shapes).distance for shapes in opposite))
            reach_min = min(reach_min, margin)
            wrong = self.false_press.margins(hand, state.control, configuration, finger)
            false_min = min(false_min, min(wrong.values()))
            samples[name] = dict(arm_q=a.tolist(), finger_q=f.tolist(), control_coordinates=configuration,
                                 clearance_mm=margin * 1000, false_press_mm={c: x * 1000 for c, x in wrong.items()},
                                 environment_pair=[solid.first, solid.second], target_pair=[target.first, target.second])
        if min(reach_min, false_min) < 0:
            return None, dict(reason="clearance" if reach_min < false_min else "false press",
                              clearance_mm=reach_min * 1000, false_press_margin_mm=false_min * 1000,
                              samples=samples, force_note=note)
        waypoints = [(arm_q, rest, {})]
        if option.stick_style:
            land = solve_point(chain, rest[finger], palm, local, normal, landing, reference[1],
                               iterations=40, tolerance_m=0.00005,
                               normal_cone_deg=self.force.cone_limit_deg)
            if land.error_m > 0.0005:
                return None, dict(reason="untilted landing IK", ik_error_mm=land.error_m * 1000, **note)
            waypoints.append((arm_q, dict(rest, **{finger: land.q}), {}))
        # Ruling 6: these are physical states, including the approach to the
        # switch and the loaded end. The reference can lie past a solid stop.
        waypoints.append((arm_q, dict(rest, **{finger: step.q}), unq_coordinates))
        waypoints.append((arm_loaded, dict(rest, **{finger: finger_loaded}), equilibrium.control_coordinates))
        verification = self.verify.path(waypoints, target=state.control, finger=finger, midline=midline,
                                        opposite=opposite)
        if not verification["certified"]:
            return None, dict(reason="finger path", path=verification, force_note=note, samples=samples)
        labels = ["rest", "land", "switch", "loaded"] if option.stick_style else ["rest", "switch", "loaded"]
        path = dict(
            model="piecewise-joint-linear", held="rest (away_fingers) for all other fingers",
            waypoints=[
                dict(label=label, arm_q=np.asarray(a).tolist(), finger_q=np.asarray(fingers[finger]).tolist(),
                     control=coordinates)
                for label, (a, fingers, coordinates) in zip(labels, waypoints, strict=True)
            ],
            certified=verification["certified"],
            minimum_mm={name: verification["minimum_mm"][name] for name in ("environment", "target", "false_press")},
        )
        record = dict(control=state.control, state=state.label, finger=finger,
                      contact=self.charts[finger][option.chart].name, contact_point=local.tolist(),
                      contact_normal=normal.tolist(), finger_q=q.tolist(), ik_error_mm=error * 1000,
                      clearance_mm=reach_min * 1000, false_press_margin_mm=false_min * 1000,
                      force_ok=True, force_note=note, path=path)
        return record, dict(control=state.control, state=state.label, samples=samples,
                            finger_path=verification, contact_cone=cone,
                            loaded_palm=loaded_palm.tolist(),
                            control_contact_m=None if control_point is None else control_point.tolist())
