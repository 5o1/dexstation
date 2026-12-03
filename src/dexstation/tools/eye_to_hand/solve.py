"""Weighted corner reprojection with three explicit gauge choices."""
from collections import defaultdict

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .geometry import apply, corners, project, transform, write_json
from .model import marker_frames, model_base_report


GAUGES = ("camera_fixed", "base_fixed", "model_base")


def parameters(calibration, gauge, gauge_camera):
    fixed = {"camera_fixed": {gauge_camera}, "base_fixed": {"base"},
             "model_base": {"base", gauge_camera}}
    return [name for name in calibration if name not in fixed[gauge]]


def poses(calibration, names, x):
    result = {name: np.asarray(pose, float) for name, pose in calibration.items()}
    for name, correction in zip(names, x.reshape(-1, 6), strict=True):
        pose = result[name].copy()
        pose[:3, 3] += correction[:3]
        pose[:3, :3] = transform(correction)[:3, :3] @ pose[:3, :3]
        result[name] = pose
    return result


def predict(observation, matrices):
    camera = observation["camera"]
    chain = (np.linalg.inv(matrices[camera]) @ matrices["base"]
             @ observation["T_base_link"] @ matrices[str(observation["id"])])
    return project(apply(chain, observation["corners"]), observation["intrinsics"])


def jacobian(function, x):
    # Central differences in meters/radians, also used for experimental design.
    steps = np.eye(len(x)) * 1e-6
    return np.column_stack([(function(x + step) - function(x - step)) / (2e-6) for step in steps])


def information(jac):
    _, values, vt = np.linalg.svd(jac, full_matrices=False)
    if len(values) != jac.shape[1] or values[-1] <= values[0] * 1e-7:
        return dict(status="ill_conditioned", condition_JtJ=None, covariance=None)
    covariance = (vt.T / values**2) @ vt
    return dict(status="ok", condition_JtJ=float((values[0]/values[-1])**2),
                covariance=covariance)


def observed(name, rows):
    # A camera or marker block without fit observations has no data; it is
    # left at its prior instead of making the whole fit rank-deficient.
    if name == "base":
        return True
    return any(name in (row["camera"], str(row["id"])) for row in rows)


def fit(observations, calibration, gauge, *, gauge_camera, camera_names):
    training = [row for row in observations if not row["held_out"]]
    requested = parameters(calibration, gauge, gauge_camera)
    names = [name for name in requested if observed(name, training)]
    unobserved = [name for name in requested if name not in names]
    x0 = np.zeros(6 * len(names))
    if not training:
        return dict(status="no_fit_observations")
    std = np.asarray([row["std_px"] for row in training])
    # Zero variance (e.g. repeated integer-valued corners) is below the precision
    # of this estimator. Retain every corner with a finite weight.
    sigma = np.maximum(.05, std)
    pixels = np.asarray([row["pixels"] for row in training])

    def residual(x):
        matrices = poses(calibration, names, x)
        return ((np.array([predict(row, matrices) for row in training]) - pixels) / sigma).ravel()

    result = least_squares(residual, x0, jac=lambda x: jacobian(residual, x), loss="linear")
    stats = information(result.jac)
    dof = len(result.fun) - len(x0)
    covariance = stats["covariance"]
    if covariance is not None and dof > 0:
        covariance *= float(result.fun @ result.fun / dof)
    else:
        covariance = None
    matrices = poses(calibration, names, result.x)
    by_pose = defaultdict(list)
    errors = []
    for row in observations:
        estimate = predict(row, matrices)
        error = np.linalg.norm(estimate - np.asarray(row["pixels"]), axis=1)
        by_pose[(row["pose"], row["held_out"])].extend(error)
        errors.append(dict(pose=row["pose"], held_out=row["held_out"], camera=row["camera"],
                           id=row["id"], predicted_px=estimate.tolist(), error_px=error.tolist()))
    training_errors = [e for row in errors if not row["held_out"] for e in row["error_px"]]
    median = float(np.median(training_errors))
    outliers = [dict(pose=row["pose"], camera=row["camera"], id=row["id"], corner=i, residual_px=e)
                for row in errors if not row["held_out"]
                for i, e in enumerate(row["error_px"]) if e > 3 * median]
    held_out = [e for row in errors if row["held_out"] for e in row["error_px"]]
    model = np.asarray(calibration["base"])
    delta_r = Rotation.from_matrix(matrices["base"][:3, :3] @ model[:3, :3].T).as_rotvec()
    delta_t = matrices["base"][:3, 3] - model[:3, 3]
    base_uncertainty = None
    if covariance is not None and "base" in names:
        start = 6 * names.index("base")
        std_base = np.sqrt(np.diag(covariance)[start:start+6])
        base_uncertainty = np.r_[1000 * std_base[:3], np.degrees(std_base[3:])].tolist()
    status = stats["status"] if result.success and dof > 0 else "failed"
    return dict(status=status, optimizer_message=result.message, gauge=gauge, free_blocks=names,
                unobserved_blocks_left_at_prior=unobserved,
                parameter_delta_m_rad=result.x.tolist(), condition_JtJ=stats["condition_JtJ"],
                covariance=None if covariance is None else covariance.tolist(),
                poses={name: pose.tolist() for name, pose in matrices.items()},
                T_base_camera={name: (np.linalg.inv(matrices["base"]) @ matrices[name]).tolist()
                               for name in camera_names},
                base_correction=dict(translation_world_mm=(1000 * delta_t).tolist(),
                                     rotation_vector_world_deg=np.degrees(delta_r).tolist(),
                                     sigma_world_mm_deg=base_uncertainty),
                held_out_rms_px=float(np.sqrt(np.mean(np.square(held_out)))) if held_out else None,
                per_pose=[dict(pose=i, held_out=h, corners=len(err),
                               rms_px=float(np.sqrt(np.mean(np.square(err)))))
                          for (i, h), err in sorted(by_pose.items())],
                fit_median_px=median, fit_residuals_over_3x_median=outliers, observations=errors)


def solve(scene, plan, detected, output):
    """Fit against the planned base, reporting the current model base separately."""
    base_model = model_base_report(scene, plan)
    side = plan["side"]
    markers = plan["markers"]
    frames = marker_frames(scene, side, plan["hand_q"][side], markers)
    observations = []
    unmodeled = []
    for row in detected["observations"]:
        key = str(row["id"])
        if key in markers:
            observations.append(dict(
                row, T_base_link=frames(row["q_rad"])[markers[key]["link"]],
                corners=corners(markers[key]["size_m"])))
        else:
            unmodeled.append({field: row[field] for field in ("pose", "camera", "id")})
    result = {gauge: fit(observations, plan["calibration"], gauge,
                         gauge_camera=plan["gauge_camera"], camera_names=plan["cameras"])
              for gauge in GAUGES}
    result.update(unmodeled_detections=unmodeled, base_model=base_model)
    write_json(output, result)
    if result["camera_fixed"]["status"] != "ok":
        raise SystemExit("Camera-fixed solve could not identify all requested parameters")
    return result
