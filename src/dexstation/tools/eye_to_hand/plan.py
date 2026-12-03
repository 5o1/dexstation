"""Plan one offline rollout using the supplied motion model and collision geometry."""
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .clearance import CollisionChecks, route_clearance
from .geometry import apply, corners, project, write_json
from .model import kinematics, marker_frames
from .solve import information, jacobian, parameters, poses, predict

MOVE_MS = 3000
HOLD_MS = 2000
COUNT = 20
MIN_COUNT = 12


def visibility(camera, marker, world_link, points_marker):
    world_marker = world_link @ marker
    world_cam = np.asarray(camera["T_world_camera"])
    ray = world_cam[:3, 3] - world_marker[:3, 3]
    cosine = float(world_marker[:3, 2] @ ray / np.linalg.norm(ray))
    angle = float(np.degrees(np.arccos(np.clip(cosine, -1., 1.))))
    points = apply(np.linalg.inv(world_cam) @ world_marker, points_marker)
    intr = camera["intrinsics"]
    if min(points[:, 2]) <= 0:
        return dict(reason="behind_camera", angle_deg=angle, pixels=None)
    pixels = project(points, intr)
    upper = np.array([intr["width"]-1, intr["height"]-1])
    border = float(np.minimum(pixels, upper-pixels).min())
    reason = "projection_pass"
    if border < 20:
        reason = "image_margin"
    elif angle > 60:
        reason = "view_angle"
    return dict(reason=reason, angle_deg=angle, margin_px=border, pixels=pixels.tolist())


def snapshot_state(arms, hands):
    return {**{s + "_arm": list(q) for s, q in arms.items()},
            **{s + "_hand": list(q) for s, q in hands.items()}}


def segmentation(view, arms, hands, side, markers, cameras, links, checks):
    view.set_state(snapshot_state(arms, hands))
    entities = {key: view.link_entity_id(side, marker["link"]) for key, marker in markers.items()}
    for name, camera in cameras.items():
        ready = {key: row for key, row in checks[name].items() if row["reason"] == "projection_pass"}
        if not ready:
            continue
        seg = view.segmentation(name)
        intr = dict(camera["intrinsics"], D=[0.]*5)
        optical = np.linalg.inv(camera["T_world_camera"])
        for key, result in ready.items():
            marker = markers[key]
            transform = optical @ links[marker["link"]] @ marker["T_link_marker"]
            pixels = project(apply(transform, corners(marker["size_m"])), intr)
            u, v = np.rint(pixels).astype(int).T
            within = (u >= 0) & (u < seg.shape[1]) & (v >= 0) & (v < seg.shape[0])
            hit = np.zeros(4, dtype=bool)
            hit[within] = seg[v[within], u[within]] == entities[key]
            result.update(corner_link_hits=hit.tolist(),
                          reason="visible" if hit.all() else "corner_off_link_or_occluded")


def choose(candidates, start, forbidden, count, secondary_cameras):
    mats = np.asarray([row["information"] for row in candidates])
    n = mats.shape[1]
    # The ridge is a search tie-breaker for rank-deficient subsets. The reported
    # objective, covariance, and condition number use the unregularized Jacobian.
    ridge = 1e-6 * np.eye(n)
    total = ridge.copy()
    remaining = list(range(len(mats)))
    picked = []
    for _ in range(count):
        values = np.linalg.slogdet(total + mats[remaining])[1]
        index = remaining.pop(int(values.argmax()))
        picked.append(index)
        total += mats[index]

    q = np.asarray([row["q"] for row in candidates])
    def order(indices):
        todo = list(indices)
        current = start
        ordered = []
        while todo:
            index = todo.pop(int(np.argmin(np.linalg.norm(q[todo] - current, axis=1))))
            ordered.append(index)
            current = q[index]
        return ordered

    def objective(ordered):
        fit = [i for k, i in enumerate(ordered, 1) if k % 5]
        ids = [-1] + [candidates[i]["sample"] for i in ordered]
        blocked = sum(edge in forbidden for edge in zip(ids, ids[1:]))
        validation_overview = sum(any(v["reason"] == "visible"
                                      for name in secondary_cameras
                                      for v in candidates[i]["visibility"][name].values())
                                  for k, i in enumerate(ordered, 1) if k % 5 == 0)
        return (-blocked, min(validation_overview, 2),
                np.linalg.slogdet(ridge + mats[fit].sum(axis=0))[1])

    ordered = order(picked)
    score = objective(ordered)
    # Deterministic pair exchanges improve the actual fit set after holdouts.
    for _ in range(8):
        best = None
        unused = sorted(set(range(len(mats))) - set(ordered))
        for old in ordered:
            for new in unused:
                trial = order([new if i == old else i for i in ordered])
                value = objective(trial)
                if value > score:
                    score = value
                    best = trial
        if best is None:
            break
        ordered = best
    return [candidates[i] for i in ordered]


def contact_sheets(view, cameras, selected, arms, hands, side, output):
    import cv2

    for name in cameras:
        tiles = []
        for pose in selected:
            state = dict(arms, **{side: pose["q"]})
            view.set_state(snapshot_state(state, hands))
            sim = view.color_bgr(name)
            for result in pose["visibility"][name].values():
                if result["reason"] == "visible":
                    cv2.polylines(sim, [np.rint(result["pixels"]).astype(np.int32)],
                                  True, (60, 255, 220), 3, cv2.LINE_AA)
            tile = cv2.resize(sim, (320, 180))
            label = f"{pose['pose']:02d}" + (" (held out)" if pose["held_out"] else "")
            cv2.putText(tile, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
            tiles.append(tile)
        while len(tiles) % 4:
            tiles.append(np.zeros_like(tiles[0]))
        sheet = np.vstack([np.hstack(tiles[i:i+4]) for i in range(0, len(tiles), 4)])
        if not cv2.imwrite(str(output / f"{name}_contact.png"), sheet):
            raise OSError("Cannot write contact sheet")


def platform_check(rollout, start, scene, limits, profile, settle_ms, band_deg, side):
    from dexstation.control.rollout_preflight import RolloutError, compile_rollout
    try:
        arrivals, warnings, facing = compile_rollout(
            rollout, start, scene=scene, limits=limits, profile=profile,
            settle_margin_ms=settle_ms, band_deg=band_deg)
    except RolloutError as exc:
        return dict(failure=dict(code=exc.code, message=str(exc), **exc.details))
    result = dict(checked_ticks=rollout["duration_ms"], warnings=warnings, facing=facing, arrival=arrivals,
                  spatial=sum(row.get("spatial_outside_refs", 0) for row in facing),
                  facing_outside=sum(row["facing_outside_refs"] for row in facing))
    # The compiler owns safety. Its arrival timestamps also establish whether
    # the planned 3 s move leaves the requested 2 s for measurement.
    for row in facing:
        if row.get("spatial_outside_refs", 0):
            result["failure"] = dict(code="spatial_outside_refs", segment=row["segment"])
            return result
    for i, (arrival, segment) in enumerate(zip(arrivals, rollout["segments"], strict=True)):
        tick = arrival.get(side+"_arm")
        if tick is None or tick > segment["start_ms"]+MOVE_MS:
            result["failure"] = dict(code="measurement_hold_timing", segment=i, arrival_ms=tick)
            break
    return result


def plan(scene, *, side, cameras, gauge_camera, markers, arms, hands, obstacles, view_factory,
         limits, profile, settle_ms, band_deg, output, samples, seed, max_count=COUNT,
         hand_table=True, other_side=True, extra_obstacles=True):
    """Design and certify a calibration route from supplied scene and measured vectors.

    The view factory opens an offline renderer for the supplied camera specs.
    Platform limits and the motion profile are the same resolved inputs used
    for offline rollout compilation.
    """
    if max_count < MIN_COUNT:
        raise ValueError(f"max_count {max_count} is below the minimum {MIN_COUNT}")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    arms = {name: np.asarray(q, float) for name, q in arms.items()}
    hands = {name: np.asarray(q, float) for name, q in hands.items()}
    markers = {str(key): value for key, value in markers.items() if value["side"] == side}
    if not markers:
        write_json(output / "plan.json", dict(side=side, status="no_marker_seed"))
        return
    base, fk = kinematics(scene, side)
    marker_fk = marker_frames(scene, side, hands[side], markers)
    calibration = dict(base=base.tolist(), **{name: value["T_world_camera"] for name, value in cameras.items()},
                       **{key: value["T_link_marker"] for key, value in markers.items()})
    names = parameters(calibration, "camera_fixed", gauge_camera)
    zeros = np.zeros(6*len(names))
    bounds = limits.command_limits[side]
    low, high = np.asarray(bounds["lower_rad"]), np.asarray(bounds["upper_rad"])
    collision = CollisionChecks(scene.spec, side, arms, hands, obstacles,
                                hand_table=hand_table, other_side=other_side, extra_obstacles=extra_obstacles)
    reasons, visibility_reasons = Counter(), Counter()

    def state(q):
        return dict(arms, **{side: q})

    def goal_residual(q, target):
        achieved = base @ fk(q)[0]
        angular = Rotation.from_matrix(achieved[:3, :3].T @ target[:3, :3]).as_rotvec()
        return np.r_[achieved[:3, 3] - target[:3, 3], .2*angular]

    rng = np.random.default_rng(seed)
    nominal = base @ fk(arms[side])[0]
    start_links = marker_fk(arms[side])
    hand = getattr(scene.spec, side + "_hand")
    palm_link = ("right_" if side == "right" else "") + hand.root_link
    palm_to_link = {name: (np.eye(4) if name == palm_link else np.linalg.inv(nominal) @ base @ pose)
                    for name, pose in start_links.items()}
    candidates = []
    with view_factory(scene, cameras, output / "sim-work") as view:
        # The clipped anchor is only an IK initial guess. Goals remain subject
        # to platform limits irrespective of which initial guess produced them.
        ik_seed = np.clip(arms[side], low + 1e-7, high - 1e-7)
        for i in range(samples):
            target = nominal.copy()
            if i:
                target[:3, 3] += rng.uniform(-.14, .14, 3)
                target[:3, :3] = Rotation.from_rotvec(rng.uniform(-.85, .85, 3)).as_matrix() @ nominal[:3, :3]
                if i % 2:
                    key = list(markers)[i % len(markers)]
                    camera = tuple(cameras)[(i//2) % len(cameras)]
                    link = markers[key]["link"]
                    world_marker = target @ palm_to_link[link] @ markers[key]["T_link_marker"]
                    aim = np.asarray(cameras[camera]["T_world_camera"])[:3, 3] - world_marker[:3, 3]
                    aim /= np.linalg.norm(aim)
                    align, _ = Rotation.align_vectors(aim[None], world_marker[None, :3, 2])
                    perturb = Rotation.from_rotvec(rng.uniform(-.65, .65, 3))
                    target[:3, :3] = (perturb * align).as_matrix() @ target[:3, :3]
            result = least_squares(goal_residual, ik_seed, args=(target,), bounds=(low, high),
                                   max_nfev=38, ftol=1e-6, xtol=1e-6, gtol=1e-6)
            q = result.x
            if np.linalg.norm(result.fun) > .008:
                reasons["ik_target_error"] += 1
                continue
            report = limits.check(state(q), hands)
            if report.spatial or report.angular or not all(all(v) for v in report.joint.values()):
                reasons["platform_limits"] += 1
                continue
            links = marker_fk(q)
            world_links = {link: base @ matrix for link, matrix in links.items()}
            checks = {name: {key: visibility(camera, marker["T_link_marker"],
                                              world_links[marker["link"]], corners(marker["size_m"]))
                             for key, marker in markers.items()}
                      for name, camera in cameras.items()}
            segmentation(view, state(q), hands, side, markers, cameras, world_links, checks)
            for name, values in checks.items():
                visibility_reasons.update(f"{name}/{value['reason']}" for value in values.values())
            records = []
            for name in cameras:
                for key, result in checks[name].items():
                    if result["reason"] == "visible":
                        marker = markers[key]
                        records.append(dict(camera=name, id=int(key), pixels=result["pixels"],
                                            intrinsics=cameras[name]["intrinsics"],
                                            T_base_link=links[marker["link"]], corners=corners(marker["size_m"])))
            if not any(record["camera"] == gauge_camera for record in records):
                reasons["no_visible_gauge_marker"] += 1
                continue
            blocked = collision.contacts(q)
            if blocked:
                reasons.update(blocked)
                continue
            jac = jacobian(lambda x: np.concatenate([predict(item, poses(calibration, names, x)).ravel()
                                                      for item in records]), zeros)
            candidates.append(dict(sample=i, q=q.tolist(), visibility=checks, jac=jac, information=jac.T @ jac))

        print(f"{side}: {len(candidates)} eligible targets, {dict(reasons)}", flush=True)
        start_pose = {name+"_arm": q.tolist() for name, q in arms.items()}
        design = dict(side=side, workbench=scene.identity["workbench"], calibration=calibration,
                      cameras=cameras, gauge_camera=gauge_camera, markers=markers,
                      start_pose_rad=start_pose, hand_q={s: q.tolist() for s, q in hands.items()},
                      collision_switches=collision.switches, obstacles=obstacles,
                      candidate_count=len(candidates), candidate_rejections=dict(reasons),
                      visibility_reasons=dict(visibility_reasons), poses=[], seed=seed, samples=samples)
        if len(candidates) < MIN_COUNT:
            write_json(output / "plan.json", dict(design, status="too_few_eligible_poses"))
            raise SystemExit(f"{side}: {len(candidates)} eligible poses; minimum is {MIN_COUNT}")

        def rollout_for(sequence):
            segments = [dict(start_ms=i*(MOVE_MS+HOLD_MS), label=f"{side} calibration pose {i+1}",
                             **{s+"_arm": list(q) for s, q in state(row["q"]).items()})
                        for i, row in enumerate(sequence)]
            return dict(schema="dexstation-rollout-v1", time_base="relative_ms", arm_units="rad",
                        duration_ms=len(segments)*(MOVE_MS+HOLD_MS), segments=segments)

        forbidden, attempts = set(), []
        compiled = None
        secondary_cameras = tuple(name for name in cameras if name != gauge_camera)
        for count in range(min(max_count, len(candidates)), MIN_COUNT - 1, -1):
            for _ in range(10):
                selected = choose(candidates, arms[side], forbidden, count, secondary_cameras)
                rollout = rollout_for(selected)
                path = route_clearance(rollout, scene.spec, profile, collision, side, arms, hands,
                                       move_ms=MOVE_MS, band_deg=band_deg)
                failure = path.get("failure")
                if failure is None:
                    compiled = platform_check(rollout, start_pose, scene, limits, profile, settle_ms, band_deg, side)
                    failure = compiled.get("failure")
                if failure is None:
                    break
                i = failure.get("segment")
                attempts.append(dict(poses=count, failure=failure))
                print(f"{side}: {count} poses failed: {failure}", flush=True)
                if i is None or not 0 <= i < len(selected):
                    break
                edge = (selected[i-1]["sample"] if i else -1, selected[i]["sample"])
                if edge in forbidden:
                    break
                forbidden.add(edge)
            if failure is None:
                break
        design["route_attempts"] = attempts
        if failure is not None:
            write_json(output / "plan.json", dict(design, status="path_failed"))
            raise SystemExit(f"{side}: no route passed collision checks and platform preflight")

        for i, row in enumerate(selected, 1):
            k = (i-1)*(MOVE_MS+HOLD_MS)
            row.update(pose=i, held_out=i % 5 == 0, hold_start_ms=k+MOVE_MS, hold_end_ms=k+MOVE_MS+HOLD_MS,
                       arrival_ms=compiled["arrival"][i-1][side+"_arm"]-k, T_base_link=fk(row["q"])[0].tolist(),
                       minimum_distances_m=collision.distances(row["q"]))
        J = np.vstack([row["jac"] for row in selected if not row["held_out"]])
        stats = information(J)
        covariance = stats.pop("covariance")
        stats["predicted_base_sigma_mm_deg_at_1px"] = None
        if covariance is not None:
            std = np.sqrt(np.diag(covariance)[:6])
            stats["predicted_base_sigma_mm_deg_at_1px"] = np.r_[1000*std[:3], np.degrees(std[3:])].tolist()
            stats["log_det_JtJ"] = float(np.linalg.slogdet(J.T @ J)[1])
        for row in selected:
            del row["jac"], row["information"]
        design["route_collision"] = path
        design.update(status="passed", duration_ms=rollout["duration_ms"], information=stats, poses=selected)
        contact_sheets(view, (gauge_camera,), selected, arms, hands, side, output)
        write_json(output / "platform_offline_check.json", compiled)
        write_json(output / "plan.json", design)
        write_json(output / "rollout.json", rollout)
        return design, rollout
