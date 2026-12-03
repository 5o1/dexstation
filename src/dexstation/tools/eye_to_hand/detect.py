"""Corner detection and monotonic-time alignment for archived rollout videos."""
import numpy as np

from .geometry import read_json, rows, intrinsics, write_json


def detector(marker_ids):
    import cv2

    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    aruco = cv2.aruco.ArucoDetector(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)

    def detect(frame):
        corners, ids, _ = aruco.detectMarkers(frame)
        if ids is None:
            return {}
        return {int(k): c.reshape(4, 2).astype(float)
                for c, k in zip(corners, ids.ravel(), strict=True) if k in marker_ids}

    return detect


def video_frames(path):
    import cv2

    video = cv2.VideoCapture(str(path))
    try:
        if not video.isOpened():
            raise ValueError(f"Cannot decode {path}")
        while True:
            ok, frame = video.read()
            if not ok:
                break
            yield frame
    finally:
        video.release()


def sample_series(steps, moving):
    samples = {}
    for step in steps:
        q = step["measured"].get(moving)
        stamp = step["measured_monotonic_ns"].get(moving)
        if q is None or stamp is None:
            continue
        if len(q) != 7 or not np.isfinite(q).all():
            raise ValueError(f"Invalid measured position for {moving}")
        if stamp in samples and q != samples[stamp]:
            raise ValueError(f"Conflicting measured positions for {moving} at {stamp}")
        samples[stamp] = q
    times = np.array(sorted(samples), dtype=np.int64)
    if len(times) < 2:
        raise ValueError(f"At least two measured samples are required for {moving}")
    return times, np.array([samples[t] for t in times])


def holds(plan, events):
    moving = plan["side"] + "_arm"
    segments = {row["payload"]["ordinal"]: row["payload"] for row in events
                if row["kind"] == "rollout_segment"}
    if sorted(segments) != list(range(len(plan["poses"]))):
        raise ValueError("Recorded rollout segments do not match the plan")
    for i, pose in enumerate(plan["poses"]):
        segment = segments[i]
        start = segment["start_ms"]
        end = segment["end_ms"]
        if start != pose["hold_start_ms"] - 3000 or end != pose["hold_end_ms"]:
            raise ValueError(f"Recorded segment {i} timing differs from the plan")
        issued = segment["issued_monotonic_ns"][moving]
        hold_end = issued + (end-start) * 1_000_000
        if i+1 in segments:
            hold_end = min(hold_end, segments[i+1]["issued_monotonic_ns"][moving])
        yield issued + (pose["hold_start_ms"]-start+300)*1_000_000, hold_end


def archive_observations(plan, episode, *, marker_ids):
    from collections import defaultdict
    from pathlib import Path

    episode = Path(episode)
    meta = read_json(episode / "episode.json")
    if meta["status"] != "complete":
        raise ValueError("Recording episode is incomplete")
    moving = plan["side"] + "_arm"
    intervals = list(holds(plan, rows(episode / "events.jsonl")))
    times, joints = sample_series(rows(episode / "workbench/steps.jsonl"), moving)
    speed_limit = np.radians(.2)
    dt = np.diff(times)
    speed = np.abs(np.diff(joints, axis=0)) / (dt[:, None] * 1e-9)
    stationary = (dt <= 250_000_000) & (speed < speed_limit).all(axis=1)
    # Each hold uses the median of the unique stationary measured samples
    # within the trimmed interval. Frame samples must be bracketed as well.
    medians = []
    for start, end in intervals:
        mask = (times[:-1] >= start) & (times[1:] < end) & stationary
        indexes = np.unique(np.r_[np.flatnonzero(mask), np.flatnonzero(mask)+1])
        medians.append(np.median(joints[indexes], axis=0).tolist() if len(indexes) else None)

    detect = detector(marker_ids)
    result = []
    diagnostics = {}
    for name in plan["cameras"]:
        directory = episode / "videos" / name
        if not directory.is_dir():
            diagnostics[name] = {"status": "missing_archive"}
            continue
        # Per the recording spec (C16/C17) a stall voids only its own interval.
        # Frames present in the ledger were received fresh and stay usable.
        # Bounded markers ({"status": "void_intervals", "intervals": [{"from_monotonic_ns",
        # "to_monotonic_ns" (null: never resumed)}]}) exclude frames strictly inside
        # each gap; the bound frames are real frames. Old markers (status "void", no
        # bounds) only record that a stall was detected.
        void = read_json(directory / "archive-void.json") if (directory / "archive-void.json").exists() else None
        void_intervals = [(span["from_monotonic_ns"],
                           float("inf") if span["to_monotonic_ns"] is None else span["to_monotonic_ns"])
                          for span in (void or {}).get("intervals", [])
                          if void["status"] == "void_intervals"]
        summary = read_json(directory / "archive-summary.json")
        if summary["error"]:
            diagnostics[name] = {"status": "archive_error", "detail": summary["error"]}
            continue
        frames = video_frames(directory / "color.mkv")
        hits = defaultdict(list)
        eligible = [0] * len(intervals)
        intr = None
        count = 0
        hold_index = 0
        previous = -1
        for i, row in enumerate(rows(directory / "frames.jsonl")):
            frame = next(frames, None)
            if frame is None or row["video_frame"] != i or row["monotonic_ns"] <= previous:
                raise ValueError(f"{name}: nonsequential video/ledger")
            count += 1
            stamp = row["monotonic_ns"]
            previous = stamp
            if any(lo < stamp < hi for lo, hi in void_intervals):
                continue
            while hold_index < len(intervals) and stamp >= intervals[hold_index][1]:
                hold_index += 1
            if hold_index == len(intervals) or stamp < intervals[hold_index][0]:
                continue
            k = np.searchsorted(times, stamp, side="right") - 1
            if k < 0 or k >= len(stationary) or not stationary[k] or medians[hold_index] is None:
                continue
            entry = intrinsics(row["camera_info"])
            if intr is not None and intr != entry:
                raise ValueError(f"{name}: camera intrinsics changed during the recording")
            intr = entry
            if frame.shape[:2] != (intr["height"], intr["width"]):
                raise ValueError(f"{name}: decoded dimensions differ from camera intrinsics")
            eligible[hold_index] += 1
            for marker, corners in detect(frame).items():
                hits[(hold_index, marker)].append((i, corners))
        if next(frames, None) is not None or count != summary["written"]:
            raise ValueError(f"{name}: video, frame ledger, and archive summary disagree")
        diagnostics[name] = dict(status="complete", void_marker=void, stationary_frames_by_pose=eligible,
                                 insufficient_marker_frames=[])
        for (i, marker), items in sorted(hits.items()):
            if len(items) < 2:
                diagnostics[name]["insufficient_marker_frames"].append(dict(pose=i+1, id=marker))
                continue
            indexes, corners = zip(*items, strict=True)
            pose = plan["poses"][i]
            result.append(dict(camera=name, id=marker, pose=pose["pose"], held_out=pose["held_out"],
                               pixels=np.mean(corners, axis=0).tolist(),
                               std_px=np.std(corners, axis=0, ddof=1).tolist(),
                               intrinsics=intr, frames=len(items), frame=int(indexes[len(items)//2]),
                               q_rad=medians[i]))
    return dict(episode=str(episode.resolve()), observations=result, diagnostics=diagnostics,
                measured_hz=float(1e9 / np.median(dt)),
                median_joint_pose_rad=medians)


def detect(plan, episode, output, *, marker_ids=None):
    """Read a completed recording and write stationary-hold observations."""
    if plan["status"] != "passed":
        raise ValueError("A passed offline plan is required")
    if marker_ids is None:
        marker_ids = {int(key) for key in plan["markers"]}
    result = archive_observations(plan, episode, marker_ids=marker_ids)
    write_json(output, result)
    return result
