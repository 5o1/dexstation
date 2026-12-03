"""Write LeRobot v3.0 data and episode videos with PyArrow; no lerobot or simulator dependency."""
from dexstation.config.environment import native_subprocess_environment
from dexstation.contracts.versions import GAMEPAD_RECORDING_FORMAT, LEROBOT_CODEBASE_VERSION, SDL3_LAYOUT_ID, VIDEO_EPISODE_FORMATS
import json
from pathlib import Path
import shutil
import subprocess

import numpy as np

from dexstation.recording.episode import read_episode, SIDES
from dexstation.recording.video import video_fps
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.contracts.profiles import EMPTY_TASK


def export_episode(source, destination, *, video=None):
    import pyarrow as pa
    import pyarrow.parquet as pq
    episode = read_episode(source)
    if episode.meta.get("task_recording", {}).get("mode") == "replace":
        raise ValueError("LeRobot export requires the global robot observations.")
    meta, rows = episode.meta, episode.workbench.rows
    if meta['status'] not in ('complete', 'partial'):
        raise ValueError('cannot export an incomplete episode')
    profile = episode.task.meta.get('task_profile') if episode.task else EMPTY_TASK
    if episode.task and profile is None:
        profile = json.loads(episode.task.meta['task_profile_text'])
    task = profile['title']
    if not rows:
        raise ValueError("cannot export an empty episode")
    action_fields = {f'{side}_arm': 'positions' for side in SIDES}
    action_fields.update({f'{side}_hand': 'motor_positions' for side in SIDES})
    last = {}
    trimmed = 0
    carried = dict.fromkeys(action_fields, 0)
    actions = []
    for row in rows:
        command = row['commands']
        missing = []
        for channel, field in action_fields.items():
            payload = command.get(channel)
            values = payload.get(field) if payload is not None else None
            if values is None:
                missing.append(channel)
            else:
                last[channel] = values
        if len(last) < len(action_fields):
            trimmed += 1
            continue
        for channel in missing:
            carried[channel] += 1
        actions.append(np.concatenate([last[channel] for channel in action_fields]))
    source_rows = len(rows)
    rows = rows[trimmed:]
    n, fps = len(rows), float(meta["fps"])
    root = Path(destination)
    root.mkdir(parents=True, exist_ok=False)
    for folder in ("meta/episodes/chunk-000", "data/chunk-000"):
        (root / folder).mkdir(parents=True)
    state = np.array([np.r_[np.asarray(r["arm_q"]).ravel(), np.asarray(r["hand_q"]).ravel()] for r in rows], np.float32)
    arrays = {"observation.state": state.reshape(n, 56), "action": np.asarray(actions, np.float32).reshape(n, 54),
              "observation.world_poses": np.array([np.r_[np.asarray(r["palm_pose_world"]).ravel(),
                                                            np.asarray(r["fingertip_pose_world"]).ravel()] for r in rows], np.float32).reshape(n, 84),
              "observation.sim_time_s": np.array([r["sim_time_s"] for r in rows], np.float64),
              "observation.wall_time_ns": np.array([r["wall_time_ns"] for r in rows], np.int64),
              "timestamp": np.arange(n, dtype=np.float32) / fps,
              "frame_index": np.arange(n, dtype=np.int64), "episode_index": np.zeros(n, np.int64),
              "index": np.arange(n, dtype=np.int64), "task_index": np.zeros(n, np.int64)}
    task_names = {}
    gamepad_signals = {}
    if episode.task:
        gamepad_signals = episode.task.meta.get('gamepad_signals', {})
        metadata = {'step', 'sim_time_s'}
        if meta['format'] not in VIDEO_EPISODE_FORMATS:
            metadata.add('cameras')
        # One source row provides channel types if every row was trimmed.
        task_rows = episode.task.rows[trimmed:] if n else episode.task.rows[:1]
        channels = set(task_rows[0]) - metadata
        if any(set(row) - metadata != channels for row in task_rows):
            raise ValueError('task channels differ across rows')
        for channel in sorted(channels):
            name = 'observation.task.' + channel
            values = [row[channel] for row in task_rows]
            declaration = gamepad_signals.get(channel)
            if declaration is not None and isinstance(values[0], dict):
                arrays[name + '.values'] = np.asarray([value['values'] for value in values], dtype=np.float32)[:n]
                task_names[name + '.values'] = declaration['channels']
                arrays[name + '.available_mask'] = np.asarray([value['available_mask'] for value in values], dtype=bool)[:n]
                task_names[name + '.available_mask'] = declaration['channels']
                name += '.control_joint_positions'
                values = [value['control_joint_positions'] for value in values]
            if isinstance(values[0], dict):
                names = sorted(values[0])
                if any(set(value) != set(names) for value in values):
                    raise ValueError('task dictionary keys differ across rows')
                task_names[name] = names
                values = [[value[key] for key in names] for value in values]
            arrays[name] = np.asarray(values)[:n]
            if arrays[name].dtype.kind not in 'biuf':
                raise ValueError(f'non-numeric task channel {channel}')
    features, columns, stats = {}, {}, {}
    state_names = [f"{s}_arm_joint_{j}" for s in SIDES for j in range(1, 8)] + [f"{s}_{j}" for s in SIDES for j in G20_JOINT_NAMES]
    action_names = state_names[:14] + [f"{s}_hand_motor_{j}" for s in SIDES for j in range(20)]
    for name, a in arrays.items():
        dtype = str(a.dtype)
        width = int(np.prod(a.shape[1:])) if a.ndim > 1 else 1
        names = state_names if name == "observation.state" else action_names if name == "action" else task_names.get(name)
        features[name] = dict(dtype=dtype, shape=list(a.shape[1:]) or [1], names=names)
        if a.dtype != bool and not np.isfinite(a).all():
            raise ValueError(f"nonfinite feature {name}")
        columns[name] = pa.array(a.reshape(n, width).tolist(), type=pa.list_(pa.from_numpy_dtype(a.dtype), width)) if a.ndim > 1 else pa.array(a)
        if n and a.dtype != bool:
            b = a.reshape(n, -1)
            stats[name] = dict(min=b.min(0).tolist(), max=b.max(0).tolist(), mean=b.mean(0).tolist(),
                               std=b.std(0).tolist(), count=[n])
    episode_meta = dict(episode_index=[0], tasks=[[task]], length=[n],
                        dataset_from_index=[0], dataset_to_index=[n],
                        **{"data/chunk_index": [0], "data/file_index": [0],
                           "meta/episodes/chunk_index": [0], "meta/episodes/file_index": [0]})
    if meta['status'] == 'partial':
        episode_meta.update(collection_status=['partial'], recovered_rows=[meta['recovery']['recovered_rows']])
    videos = dict(episode.video_streams) if n else {}
    if video and n:
        probe = json.loads(subprocess.check_output(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
                                                    "-show_streams", "-of", "json", str(video)], text=True, env=native_subprocess_environment()))["streams"][0]
        num, den = map(int, probe["r_frame_rate"].split("/"))
        if int(probe["nb_read_frames"]) != source_rows or not np.isclose(num / den, fps):
            raise ValueError("optional video must have exactly one aligned frame per row and match fps")
        if 'operator' in videos:
            raise ValueError("optional video conflicts with the declared operator camera")
        videos['operator'] = (video, probe)
    for name, (video_path, probe) in videos.items():
        key = f"observation.images.{name}"
        path = root / f"videos/{key}/chunk-000/file-000.mp4"
        path.parent.mkdir(parents=True)
        shutil.copyfile(video_path, path)
        camera_fps = video_fps(episode.camera_videos[name]) if name in episode.camera_videos else fps
        features[key] = dict(dtype="video", shape=[probe["height"], probe["width"], 3], names=["height", "width", "channels"],
                             info={"video.height": probe["height"], "video.width": probe["width"], "video.fps": camera_fps,
                                   "video.codec": probe["codec_name"], "video.pix_fmt": probe["pix_fmt"],
                                   "video.is_depth_map": False, "has_audio": False, "video.channels": 3})
        for k, v in {"chunk_index": 0, "file_index": 0, "from_timestamp": trimmed / fps, "to_timestamp": source_rows / fps}.items():
            episode_meta[f"videos/{key}/{k}"] = [v]
    pq.write_table(pa.table(columns), root / "data/chunk-000/file-000.parquet")
    pq.write_table(pa.table(episode_meta), root / "meta/episodes/chunk-000/file-000.parquet")
    # Preserve the pandas index semantics used by LeRobot's task lookup, without
    # requiring pandas in data-tools.
    tasks = pa.table({"task_index": [0], "__index_level_0__": [task]})
    pandas_metadata = {"index_columns": ["__index_level_0__"], "column_indexes": [],
                       "columns": [{"name": "task_index", "field_name": "task_index", "pandas_type": "int64", "numpy_type": "int64", "metadata": None},
                                   {"name": None, "field_name": "__index_level_0__", "pandas_type": "unicode", "numpy_type": "object", "metadata": None}],
                       "creator": {"library": "pyarrow", "version": pa.__version__}, "pandas_version": "2.0.0"}
    tasks = tasks.replace_schema_metadata({b"pandas": json.dumps(pandas_metadata).encode()})
    pq.write_table(tasks, root / "meta/tasks.parquet")
    info = dict(codebase_version=LEROBOT_CODEBASE_VERSION, robot_type="ar5_dual_l25_collection", fps=fps,
                total_episodes=1, total_frames=n, total_tasks=1, chunks_size=1000,
                data_files_size_in_mb=100, video_files_size_in_mb=200, splits={"train": "0:1"},
                data_path="data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
                video_path="videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4", features=features)
    (root / "meta/info.json").write_text(json.dumps(info, indent=2) + "\n")
    (root / "meta/stats.json").write_text(json.dumps(stats) + "\n")
    collection = dict(episode=meta, leading_rows_trimmed=trimmed, carried_forward_rows=carried,
        state_units=["rad"] * 56, action_units=["rad"] * 14 + ["motor_0_255"] * 40,
        timestamp_semantics="uniform collection grid; actual engine and Unix clocks are separate features")
    if gamepad_signals:
        collection["gamepad_signals"] = gamepad_signals
    elif episode.task and episode.task.format == GAMEPAD_RECORDING_FORMAT:
        collection["gamepad_signals"] = {"gamepad": {"layout_id": SDL3_LAYOUT_ID}}
    (root / "meta/collection.json").write_text(json.dumps(collection, indent=2) + "\n")
    # Parquet roundtrip here; native LeRobot validation is a different environment.
    loaded = pq.read_table(root / "data/chunk-000/file-000.parquet")
    for name, a in arrays.items():
        if not np.array_equal(np.asarray(loaded[name].to_pylist()).reshape(a.shape), a):
            raise ValueError(f"Parquet roundtrip differs: {name}")
    return dict(rows=n, features={k: v["shape"] for k, v in features.items()}, codebase_version=LEROBOT_CODEBASE_VERSION)
