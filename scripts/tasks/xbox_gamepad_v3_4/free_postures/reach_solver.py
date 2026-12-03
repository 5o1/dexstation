"""Finger option solves, continuous reach rows, and exact entry verification."""

from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import least_squares

from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import solve_point
from charts import distal_charts, trigger_face
from mechanics import Mechanics
from solve_autopilot_poses import MIDLINE_M
from verify import PathVerifier, StaticFalsePress
from verify_geometry import minimum_clearance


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

    def reference(self, arm_q, state, option, variables, local, palm):
        finger = option.finger
        count = len(self.hand.fingers[finger].active)
        q = variables[:count]
        j = self.force.jacobians(arm_q, finger, q, local, palm)
        compliance = j[-2] + j[-1]
        if option.stick_style:
            ref = self.force.stick_reference(state, option.stick_style, compliance)
            return j, ref, math.inf
        rest = self.controls.buttons[state.control].point
        inset = math.inf
        if state.control in self.trigger_faces:
            trigger = self.trigger_faces[state.control]
            rest = trigger.point(variables[count:] / 1000)
            inset = trigger.inset(rest)
        return j, self.force.button_reference(state, rest, compliance), inset

    def observe(self, arm_q, state, option, variables, palm=None, facet=None):
        if palm is None:
            palm = self.arm.hand_pose(arm_q)
        chart = self.charts[option.finger][option.chart] if facet is None else facet
        j, reference, inset = self.reference(arm_q, state, option, variables, chart.seed, palm)
        # Project the requested material point onto the chosen continuous chart.
        distal = j[1]
        local, normal = chart.closest(distal[:3, :3].T @ (reference[0] - distal[:3, 3]))
        j, reference, inset = self.reference(arm_q, state, option, variables, local, palm)
        away = self.force.cosine - (distal[:3, :3] @ normal) @ reference[1]
        delta = j[0] - reference[0]
        return delta, float(away), inset, local, normal, j, reference

    def solve_option(self, arm_q, rest, state, option, *, initial=None, evaluations=35):
        lo, hi = self.bounds(option, state.control)
        if initial is None:
            chart = self.charts[option.finger][option.chart]
            variables = np.r_[rest[option.finger], np.zeros(len(lo) - len(rest[option.finger]))]
            variables = np.clip(variables, lo, hi)
            palm = self.arm.hand_pose(arm_q)
            _, reference, _ = self.reference(arm_q, state, option, variables, chart.seed, palm)
            # Use the station's existing DLS for the first iterate only.
            k = len(rest[option.finger])
            initial_q = solve_point(self.hand.fingers[option.finger], variables[:k], palm,
                                    chart.seed, chart.closest(chart.seed)[1], reference[0], reference[1],
                                    normal_cone_deg=math.degrees(math.atan(self.force.mu)),
                                    iterations=18).q
            initial = np.r_[initial_q, variables[k:]]
        palm = self.arm.hand_pose(arm_q)

        def residual(variables):
            displacement, normal, inset, _, _, j, reference = self.observe(arm_q, state, option, variables, palm)
            force = math.inf if option.stick_style else self.force.button_barrier(state, j[0], reference)[0]
            return np.r_[displacement, max(normal, 0) * 0.01, min(inset, 0), min(force, 0)] * 1000

        solve = least_squares(residual, np.clip(initial, lo, hi), bounds=(lo, hi), max_nfev=evaluations)
        error, normal, inset, local, n, *_ = self.observe(arm_q, state, option, solve.x, palm)
        return Reach(state, option, solve.x, local, n, float(np.linalg.norm(error)), normal, inset)

    def certify(self, arm_q, rest, reach, *, midline=True, opposite=()):
        option, state = reach.option, reach.state
        finger = option.finger
        chain = self.hand.fingers[finger]
        palm = self.arm.hand_pose(arm_q)
        q = reach.variables[:len(chain.active)]
        local, normal = reach.local, reach.normal
        jacobians, reference, inset = self.reference(arm_q, state, option, reach.variables, local, palm)
        error = float(np.linalg.norm(jacobians[0] - reference[0]))
        cone = float((jacobians[1][:3, :3] @ normal) @ reference[1])
        point_ok = error <= 0.0005 and cone >= self.force.cosine and inset >= 0
        if not point_ok:
            reason = "IK" if error > 0.0005 else "contact cone" if cone < self.force.cosine else "trigger inset"
            return None, dict(reason=reason, ik_error_mm=error * 1000,
                              cone_margin=cone - self.force.cosine, trigger_inset_mm=1000 * inset if np.isfinite(inset) else None)
        if option.stick_style:
            _, push, planned, landing, plan_note = reference
            equilibrium, note, force_ok = self.force.stick_equilibrium(
                state, option.stick_style, jacobians[0], jacobians[-2] + jacobians[-1]
            )
            note["reference_tilt_lead_rad"] = plan_note["reference_tilt_lead_rad"]
            unq_coordinates = planned.control_coordinates
            unloaded_point = planned.point
        else:
            _, push, force_data = reference
            equilibrium, note, force_ok = self.force.button_equilibrium(state, jacobians, reference)
            button = self.controls.buttons[state.control]
            unloaded_point = self.force.world_point(self.controls.position(button, button.switch, force_data[-1]))
            unq_coordinates = {button.joint: button.sign * button.switch}
            landing = None
        if not force_ok:
            return None, dict(reason="static force equilibrium", **note)
        step = solve_point(chain, q, palm, local, normal, unloaded_point, push,
                           iterations=40, tolerance_m=0.00005,
                           normal_cone_deg=math.degrees(math.atan(self.force.mu)))
        if step.error_m > 0.0005:
            return None, dict(reason="unloaded switch IK", error_mm=step.error_m * 1000)
        _, _, ja, jf, ca, _ = jacobians
        arm_loaded = arm_q - (ja.T @ equilibrium.force) / self.force.arm_k
        finger_loaded = q - (jf.T @ equilibrium.force) / self.force.hand_k
        if ((arm_q < self.arm.lower).any() or (arm_q > self.arm.upper).any()
                or (finger_loaded < chain.lower).any() or (finger_loaded > chain.upper).any()):
            return None, dict(reason="joint limit at loaded or commanded configuration")
        loaded_palm = self.arm.hand_pose(arm_loaded)
        note["palm_deflection_mm"] = float(np.linalg.norm(ca @ equilibrium.force) * 1000)
        reach_min = math.inf
        false_min = math.inf
        samples = {}
        for name, a, f, configuration in (
            ("loaded", arm_loaded, finger_loaded, equilibrium.control_coordinates),
            ("unloaded", arm_q, step.q, unq_coordinates),
        ):
            hand = self.geometry.hand(self.side, dict(rest, **{finger: f}), self.arm.hand_pose(a))
            distal = tuple(m for m in hand if m.name.startswith(f"{finger}_distal:"))
            others = tuple(m for m in hand if not m.name.startswith(f"{finger}_distal:"))
            arm_mesh = self.geometry.arm(self.side, a)
            target_link = self.controls.geometry[state.control]["link"]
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
            samples[name] = dict(arm_q=a.tolist(), finger_q=f.tolist(),
                                 control_coordinates=configuration, clearance_mm=margin * 1000,
                                 false_press_mm={c: x * 1000 for c, x in wrong.items()})
        if min(reach_min, false_min) < 0:
            return None, dict(reason="clearance" if reach_min < false_min else "false press",
                              clearance_mm=reach_min * 1000, false_press_margin_mm=false_min * 1000,
                              samples=samples)
        waypoints = [(arm_q, rest, {})]
        if option.stick_style:
            land = solve_point(chain, rest[finger], palm, local, normal, landing, reference[1],
                               iterations=40, tolerance_m=0.00005,
                               normal_cone_deg=math.degrees(math.atan(self.force.mu)))
            if land.error_m > 0.0005:
                return None, dict(reason="untilted landing IK", ik_error_mm=land.error_m * 1000)
            waypoints.append((arm_q, dict(rest, **{finger: land.q}), {}))
        waypoints.append((arm_q, dict(rest, **{finger: q}), equilibrium.control_coordinates))
        verification = self.verify.path(waypoints, target=state.control, finger=finger,
                                        midline=midline, opposite=opposite)
        if not verification["certified"]:
            return None, dict(reason="finger path", path=verification)
        record = dict(control=state.control, state=state.label, finger=finger,
                      contact=self.charts[finger][option.chart].name, contact_point=local.tolist(),
                      contact_normal=normal.tolist(), finger_q=q.tolist(), ik_error_mm=error * 1000,
                      clearance_mm=reach_min * 1000, false_press_margin_mm=false_min * 1000,
                      force_ok=True, force_note=note)
        return record, dict(samples=samples, finger_path=verification, loaded_palm=loaded_palm.tolist())
