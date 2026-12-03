"""Declared drive trajectory and exact swept clearance for free-posture arm paths."""

import argparse
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import lsq_linear, minimize

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES, mimic_joints
from dexstation.model.mechanics import urdf_mass_matrix
from dexstation.task_plugins.xbox_gamepad_v3_4.autopilot_ik import FINGER_JOINTS
from model import bounded_polyline
from rest_signal import make_backend, manifest
from solve import reach_setup, save
from station_check import DT, digest, revision, stamp
from transit_check import prepare_motion


def projected_drives(spec, side, order):
    prefix = "right_" if side == "right" else ""
    followers = {prefix+c: (prefix+p, ratio) for c, (p, ratio) in
                 mimic_joints(side, getattr(spec, "hand_model", None)).items()}
    free = [name for name in order if name not in followers]
    projection = np.zeros((len(order), len(free)))
    for i, name in enumerate(order):
        parent, ratio = followers.get(name, (name, 1.0))
        projection[i, free.index(parent)] = ratio
    return followers, free, projection


def filtered_references(backend, side, ticks, events):
    """Use the same instantiated JointMotion and command packets as native playback."""
    motion = backend.motion
    order = backend.joint_order[side]
    names = {"arm": tuple(getattr(backend.spec, side + "_arm").joint_names),
             "hand": tuple(("right_" if side == "right" else "") + n for n in G20_JOINT_NAMES)}
    references = np.empty((ticks, len(order)))
    for tick in range(ticks):
        if tick in events:
            motion.accept(events[tick])
        motion.advance_to(tick * DT, return_commands=False)
        for kind, group in names.items():
            references[tick, [order.index(n) for n in group]] = motion.filtered[f"{side}_{kind}"]
    gains = motion.drive_parameters(side, backend="sapien")
    parameters = {}
    for key in ("stiffness", "damping", "armature", "force_limit"):
        by_name = {}
        for kind, group in names.items():
            value = gains[kind][key]
            if value is None:
                value = np.full(len(group), np.inf)
            by_name.update(zip(group, value, strict=True))
        parameters[key] = np.asarray([by_name[n] for n in order])
    return references, parameters


def bounded_velocity(matrix, rhs, seed, low, high):
    result = minimize(lambda x: .5 * x @ (matrix @ x) - rhs @ x, np.clip(seed, low, high),
                      method="L-BFGS-B", jac=lambda x: matrix @ x - rhs,
                      bounds=list(zip(low, high, strict=True)),
                      options={"ftol": 1e-14, "gtol": 1e-9, "maxiter": 80})
    if result.success and np.isfinite(result.x).all():
        return result.x
    # The SPD quadratic is a bounded least-squares problem after Cholesky.
    # Eliminate exact ties so BVLS sees only strictly ordered bounds.
    fixed = low == high
    free = ~fixed
    value = low.copy()
    if np.any(free):
        factor = np.linalg.cholesky(matrix[np.ix_(free, free)])
        target = np.linalg.solve(factor, rhs[free] - matrix[np.ix_(free, fixed)] @ value[fixed])
        recovered = lsq_linear(factor.T, target, bounds=(low[free], high[free]), method="bvls", tol=1e-12)
        if not recovered.success or not np.isfinite(recovered.x).all():
            raise ValueError(f"joint limits did not resolve: {recovered.message}")
        value[free] = recovered.x
    return value


def integrate_drives(urdf, spec, side, order, initial, velocity, references, parameters):
    """Implicit force-mode drive with the declared URDF link inertia.

    Gravity and Coriolis are compensated by CollectionSapienBackend.step.
    Shared dynamics include the hand and the authored constant mimic ratios.
    """
    followers, free, P = projected_drives(spec, side, order)
    indices = [order.index(n) for n in free]
    q, v = initial[indices].copy(), velocity[indices].copy()
    limits = {j.get("name"): j.find("limit") for j in urdf.findall("joint")}
    hard_limits = {n: tuple(float(limits[n].get(edge, default))
                            for edge, default in (("lower", "-inf"), ("upper", "inf"))) for n in order}
    bounds = np.array([hard_limits[n] for n in free])
    for joint, (parent, ratio) in followers.items():
        i = free.index(parent)
        lo, hi = sorted(x / ratio for x in hard_limits[joint])
        bounds[i] = [max(lo, bounds[i, 0]), min(hi, bounds[i, 1])]
    q = np.clip(q, bounds[:, 0], bounds[:, 1])
    K, D, armature, effort = (parameters[k] for k in ("stiffness", "damping", "armature", "force_limit"))
    linear = D + DT * K
    inertia_names = [j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"]
    reorder = [inertia_names.index(n) for n in order]
    row_order = np.ix_(reorder, reorder)
    mass_add = P.T @ np.diag(armature) @ P
    trajectory = [P @ q]
    for target in references:
        positions = trajectory[-1]
        full_mass, order_in_urdf = urdf_mass_matrix(urdf, dict(zip(order, positions, strict=True)))
        if order_in_urdf != inertia_names:
            raise ValueError("URDF inertia joint order changed")
        M = P.T @ full_mass[row_order] @ P + mass_add
        requested = K * (target - positions)
        free_drives = np.ones(len(order), bool)
        limited_forces = np.zeros(len(order))
        low, high = (bounds[:, 0] - q) / DT, (bounds[:, 1] - q) / DT
        for _ in range(len(order) + 1):
            lhs = M + DT * (P.T @ (np.where(free_drives, linear, 0.)[:, None] * P))
            rhs = M @ v + DT * (P.T @ np.where(free_drives, requested, limited_forces))
            next_v = np.linalg.solve(lhs, rhs)
            if np.any(next_v < low) or np.any(next_v > high):
                next_v = bounded_velocity(lhs, rhs, next_v, low, high)
            torque = requested - linear * (P @ next_v)
            active = abs(torque) <= effort
            if np.array_equal(active, free_drives):
                break
            free_drives = active
            limited_forces = np.clip(torque, -effort, effort)
        else:
            raise ValueError("drive effort limits did not settle")
        q = np.clip(q + DT * next_v, bounds[:, 0], bounds[:, 1])
        v = next_v
        trajectory.append(P @ q)
    return np.asarray(trajectory)


def predict(frozen, name, out, resources):
    trial = frozen["trials"][name]
    side = trial["side"]
    backend = make_backend(frozen["scene"], frozen["gamepad_root_pose"], out / "scene", resources)
    start, arrival, ticks, events = prepare_motion(backend, frozen, name)
    robot = backend.robots[side]
    order = backend.joint_order[side]
    refs, params = filtered_references(backend, side, ticks, events)
    urdf_file = out / "scene" / (side + "_physics.urdf")
    q = integrate_drives(ET.parse(urdf_file).getroot(), backend.spec, side, order,
                         robot.get_qpos(), robot.get_qvel(), refs, params)
    if backend._ticks:
        raise ValueError("declared trajectory computation must not step physics")
    np.savez_compressed(out / "trajectory.npz", qpos=q, reference=refs, joint_names=order)
    report = dict(trial=name, side=side, arm_start_tick=start, arrival_tick=arrival, window_ticks=ticks,
                  solver_commit=revision(), arm_profile=backend.motion.profile["arm"],
                  urdf_sha256=digest(urdf_file),
                  parameters={k:[None if not np.isfinite(x) else float(x) for x in v] for k,v in params.items()})
    save(out / "prediction.json", report)
    return report


def joints_and_frames(model, joint_names, qpos):
    side = model.side
    prefix = "right_" if side == "right" else ""
    arm_indices = [joint_names.index(n) for n in model.arm.chain.active]
    finger_indices = {f:[joint_names.index(prefix+n) for n in names] for f,names in FINGER_JOINTS.items()}
    arm = qpos[arm_indices]
    fingers = {f:qpos[idx] for f,idx in finger_indices.items()}
    world = model.geometry
    frames = world.hand_frames(side, fingers, model.arm.hand_pose(arm))
    frames.update(model.arm.chain.link_frames(arm, world.inverse @ model.arm.base))
    return arm, fingers, frames


def vertex_residual(model, names, predicted, measured):
    """Max residual of any checked mesh vertex at matching physics ticks."""
    if predicted.shape != measured.shape:
        raise ValueError("model and measurement streams do not share the same shape")
    vertices = dict(model.geometry.hand_vertices[model.side])
    for link, meshes in model.geometry.arm_solids[model.side].items():
        vertices[link] = np.unique(np.concatenate([mesh.vertices for mesh in meshes]), axis=0)
    maximum, at, binding = 0.0, 0, ""
    for i, (prediction, observation) in enumerate(zip(predicted, measured, strict=True)):
        _, _, a = joints_and_frames(model, names, prediction)
        _, _, b = joints_and_frames(model, names, observation)
        for link, material in vertices.items():
            delta = a[link] - b[link]
            gap = float(np.linalg.norm(material @ delta[:3, :3].T + delta[:3, 3], axis=1).max())
            if gap > maximum:
                maximum, at, binding = gap, i, link
    return maximum, at, binding


def arm_path_proof(model, names, qpos, sigma_m, *, opposite=()):
    """Inflate the declared path by empirical sigma and its bounded chord error."""
    samples = []
    for q in qpos:
        arm, fingers, _ = joints_and_frames(model, names, q)
        samples.append(np.concatenate([arm, *(fingers[f] for f in FINGER_JOINTS)]))
    radii = np.concatenate([model.verify.arm_radii, *(model.verify.finger_radii[f] for f in FINGER_JOINTS)])
    kept, chord = bounded_polyline(samples, radii, .00005)

    def verify(indices, tube):
        path = []
        for i in indices:
            arm, fingers, _ = joints_and_frames(model, names, qpos[i])
            path.append((arm, fingers, {}))
        return model.verify.path(path, diagnostics=False, arm_transit=True, arm_tube_m=tube,
                                 segment_bounds=True, opposite=opposite)

    proof = verify(kept, sigma_m + chord)
    refined = []
    segments = []
    adjusted = {}
    for i, segment in enumerate(proof["segments"]):
        tube = sigma_m + chord
        if not segment["certified"] and chord:
            # Keep the empirical tube fixed and remove the chord allowance
            # on rejected intervals by using all their original 1 kHz knots.
            dense = verify(range(kept[i], kept[i + 1] + 1), sigma_m)
            refined.append(i)
            proof["refinement_levels"] = max(proof["refinement_levels"], dense["refinement_levels"])
            proof["rocker_pairs_checked"] |= dense["rocker_pairs_checked"]
            proof["rocker_non_target_contact_seen"] |= dense["rocker_non_target_contact_seen"]
            segment = {"certified": dense["certified"], "minimum_mm": dense["minimum_mm"]}
            tube = sigma_m
        segments.append(dict(segment, inflation_tube_mm=1000 * tube))
        for k, value in segment["minimum_mm"].items():
            adjusted[k] = min(adjusted.get(k, math.inf), value - 1000 * tube)
    proof["certified"] = all(segment["certified"] for segment in segments)
    proof["minimum_mm"] = {k:min(s["minimum_mm"].get(k, math.inf) for s in segments) for k in adjusted}
    proof.update(segments=segments, minimum_after_tube_mm=adjusted, refined_intervals=refined)
    proof.update(sigma_mm=1000*sigma_m, chord_bound_mm=1000*chord, modeled_waypoint_count=len(kept))
    return proof


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("predict", "residual", "verify"))
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--trial", required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--prediction", type=Path)
    parser.add_argument("--measured", type=Path)
    parser.add_argument("--sigma", type=Path)
    parser.add_argument("--resources", type=Path, default=os.environ.get("XBOX_GAMEPAD_PHYSICS_RESOURCES"))
    args = parser.parse_args()
    frozen, checksum = manifest(args.manifest)
    args.out.mkdir(exist_ok=False, parents=True)
    if args.mode == "predict":
        record = predict(frozen, args.trial, args.out, args.resources)
        save(args.out / "prediction.json", dict(record, input_manifest_sha256=checksum))
        return
    case = json.loads((args.prediction / "prediction.json").read_text())
    if case["trial"] != args.trial or case["input_manifest_sha256"] != checksum:
        raise ValueError("prediction does not match the requested frozen trial")
    _, _, model = reach_setup(SimpleNamespace(out=args.out, side=case["side"], resources=args.resources))
    data = np.load(args.prediction / "trajectory.npz")
    names = data["joint_names"].tolist()
    start = case["arm_start_tick"]
    if args.mode == "residual":
        native = np.load(args.measured / "tracking.npz")
        if native["qpos"].shape[0] != case["window_ticks"]:
            raise ValueError("native lookup has a different tick count")
        error, offset, link = vertex_residual(model, names, data["qpos"][start+1:], native["qpos"][start:])
        result = dict(trial=args.trial, max_vertex_residual_m=error, sample_tick=offset+start+1, link=link,
                      input_manifest_sha256=checksum, measured_sha256=digest(args.measured / "tracking.npz"))
    else:
        calibration = json.loads(args.sigma.read_text())
        sigma = calibration["sigma_m"]
        if not math.isfinite(sigma) or sigma < 0:
            raise ValueError("sigma must be finite and nonnegative")
        result = arm_path_proof(model, names, data["qpos"][start:], sigma)
        result.update(trial=args.trial, input_manifest_sha256=checksum, sigma_sha256=digest(args.sigma))
    save(args.out / "result.json", dict(result, evaluated_utc=stamp()))
    print(result, flush=True)


if __name__ == "__main__":
    main()
