"""Render the held-out poses with the fitted base and camera poses."""
from pathlib import Path

import numpy as np

from .detect import video_frames
from .geometry import write_json
from .model import model_base_report
from .plan import snapshot_state


def archived_images(episode, camera, targets):
    pending = set(targets)
    if not pending:
        return
    for i, image in enumerate(video_frames(episode / "videos" / camera / "color.mkv")):
        if i in pending:
            yield i, image
            pending.remove(i)
        if not pending:
            return
    raise ValueError(f"{camera}: validation frames absent: {sorted(pending)}")


def validate(scene, plan, detected, fit, output, *, view_factory):
    """Compare recorded hold frames with the fit in the original plan frame."""
    import cv2

    if fit["status"] != "ok":
        raise ValueError("A full-rank camera-fixed fit is required")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    base_model = model_base_report(scene, plan)
    matrices = fit["poses"]
    validation = dict(held_out_rms_px=fit["held_out_rms_px"], cameras={}, base_model=base_model)
    by_camera = {}
    cameras = {}
    for camera in plan["cameras"]:
        by_pose = {}
        for row in detected["observations"]:
            if row["held_out"] and row["camera"] == camera and str(row["id"]) in plan["markers"]:
                by_pose.setdefault(row["pose"], []).append(row)
        by_camera[camera] = list(sorted(by_pose.items()))[:2]
        if by_pose:
            first = next(iter(by_pose.values()))[0]
            cameras[camera] = dict(T_world_camera=matrices[camera], intrinsics=first["intrinsics"])
    side = plan["side"]
    with view_factory(scene, cameras, output / "sim-work") as view:
        view.set_base_pose(side, matrices["base"])
        for camera, entries in by_camera.items():
            selected = {rows[0]["frame"]: (pose, rows) for pose, rows in entries}
            result = []
            for i, frame in archived_images(Path(detected["episode"]), camera, selected):
                pose, observations = selected[i]
                arms = {s: plan["start_pose_rad"][s+"_arm"] for s in ("left", "right")}
                arms[side] = observations[0]["q_rad"]
                view.set_state(snapshot_state(arms, plan["hand_q"]))
                sim = view.color_bgr(camera)
                intr = cameras[camera]["intrinsics"]
                if any(intr["D"]):
                    grid = np.indices(frame.shape[:2])[::-1].transpose(1, 2, 0).astype(np.float32)
                    K, D = np.asarray(intr["K"]), np.asarray(intr["D"])
                    remap = cv2.undistortPoints(grid.reshape(-1, 1, 2), K, D, P=K)
                    sim = cv2.remap(sim, remap.reshape(grid.shape), None, cv2.INTER_LINEAR)
                blend = cv2.addWeighted(frame, .55, sim, .45, 0)
                for row in observations:
                    predicted = next(item for item in fit["observations"]
                                     if (item["pose"], item["camera"], item["id"]) ==
                                     (pose, camera, row["id"]))
                    for points, color in [(row["pixels"], (0, 255, 0)),
                                          (predicted["predicted_px"], (255, 0, 255))]:
                        cv2.polylines(blend, [np.rint(points).astype(np.int32)], True, color, 2)
                path = output / f"{camera}_hold_{pose:02}.png"
                if not cv2.imwrite(str(path), blend):
                    raise OSError(f"Cannot write {path}")
                result.append(dict(pose=pose, image=str(path), frame=i))
            validation["cameras"][camera] = dict(overlays=result, required=2)
    write_json(output / "validation.json", validation)
    if any(len(row["overlays"]) < 2 for row in validation["cameras"].values()):
        raise SystemExit("Fewer than two usable held-out observations for at least one camera")
