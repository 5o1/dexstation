# Task-declared recording

Use `recording` in `task.json` to choose platform topics, cameras, and external ROS 2 topics for each episode. A task with no declaration, or with a legacy declaration containing only `format`, uses the global recorder.

```json
{
  "recording": {
    "mode": "extend",
    "topics": [
      {"topic": "tabletop/cube_height_m", "encoder": "dexstation.task_plugins.tabletop_cube_grasp:CubeHeightCsv"},
      {"topic": "task/cube_pose", "encoder": "npz", "options": {"chunk_size": 128}},
      {"topic": "robot/control", "encoder": "jsonl"}
    ],
    "cameras": [{"name": "table", "fps": 30}],
    "ros2": [{"topic": "/task/state", "type": "std_msgs/msg/String", "encoder": "jsonl"}]
  }
}
```

- `mode` chooses `extend` for the global recording plus the declared streams, or `replace` for the declared streams plus episode metadata and clock rows. Replace episodes have no global robot, task, or input samples. Use extend for trajectory replay or LeRobot export.
- `format` keeps the task’s existing layer format identifier. A custom declaration can omit it.
- `topics` entries have a topic name or shell-style pattern, an encoder, and optional encoder-specific `options`.
- `cameras` entries select declared views. A selected camera’s FPS overrides its global archive FPS. Simulated cameras use mmap and NVENC at 1–60 FPS with a 60 Hz control clock. Bound real station cameras use their existing NVENC archive at 1–30 FPS. The active mode uses the applicable camera declarations. Explicitly selected real cameras use video in place of their global PNG capture. The certified rollout camera list remains governed by its certificate.
- `ros2` entries specify a ROS 2 topic, an installed message type, and an encoder. The recorder uses the station’s ROS 2 environment and sensor-data QoS for the episode. It converts received messages to plain data and delivers them directly to their encoders.

## Publish and subscribe in Python

Task actions, the optional `observe(context, observation)` and `configure_recording(context)` hooks, and source factories share the session’s bus and encoder registry. A source can keep these references and publish from its own thread.

```python
context.topics.publish("tabletop/cube_height_m", height_m)
unsubscribe = context.topics.subscribe("tabletop/*", callback)
context.recording.register_encoder("cube_height_csv", CubeHeightCsv)
```

`publish(topic, value, *, stamp=None)` accepts JSON-compatible data or NumPy arrays and takes a snapshot of the value. A callback receives a read-only `TopicSample(topic, value, stamp)` on the publishing thread. `TopicStamp(sim_time_s, monotonic_ns)` defaults to the last control tick and the host monotonic clock at publication. The simulation time is null before a session clock is set. The built-in topics are `robot`, `robot/control` when provided, `task`, `task/object_poses`, and `task/<channel>`. Camera pixels go directly to the camera archive.

## Write encoders

Use a registered name or a Python import such as `package.module:Factory`. A factory provides `open(episode_dir, spec) -> writer`; a zero-argument constructor may return the factory object. `spec` exposes `topic`, `encoder`, `options`, `type` (ROS 2 only), and `directory` (the stream’s output directory). Writers provide `write(sample)` and `close()`. The lab user controls the task and encoder code.

`jsonl` stores the topic, stamp, and value in one JSON object per line. `npz` writes numbered chunks of numeric or boolean samples with a fixed dtype and shape. Its arrays are `values`, `topic`, `sim_time_s`, and `monotonic_ns`. Missing simulation time is stored as NaN. The default chunk size is 128. Each declaration has a numbered directory under `streams/`. The episode integrity data reports the directory, samples written, queue drops, and encoder or ROS errors. A full queue drops an incoming sample.

The `tabletop_cube_grasp` task’s `observe` hook publishes cube height every tick. Its `CubeHeightCsv` encoder writes `streams/000/cube_height.csv` with both timestamps.

## Read topics upstream

- `GET /api/v1/topics` lists names, last stamps, and observed rates in hertz. The existing event stream carries the same topic catalog.
- `GET /api/v1/topics/{name}` returns the latest value and stamp. A topic with no sample returns 404. NumPy arrays are represented as JSON arrays.
- `GET /api/v1/config` includes the recording declaration in each applicable entry in `tasks`.
- The MCP adapter exposes `list_topics` and `read_topic`, with a `name` argument for `read_topic`.
