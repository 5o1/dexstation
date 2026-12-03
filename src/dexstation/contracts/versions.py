"""Identifiers emitted by the existing file formats and public interfaces.

Values describe independent existing contracts; this table does not establish a
new compatibility policy or change the versions serialized by any producer.
"""

LEGACY_EPISODE_FORMAT = "dexhand-episode-v1"
PNG_EPISODE_FORMAT = "dexhand-episode-v2"
FIRST_VIDEO_EPISODE_FORMAT = "dexhand-episode-v3"
EPISODE_FORMAT = "dexhand-episode-v4"
VIDEO_EPISODE_FORMATS = (FIRST_VIDEO_EPISODE_FORMAT, EPISODE_FORMAT)
WORKBENCH_FORMAT = "dexhand-workbench-rec-v1"
TASK_RECORDING_FORMAT = "dexhand-task-rec-v1"
LEGACY_REAL_RECORDING_FORMAT = "dexstation-real-v1"
REAL_RECORDING_FORMAT = "dexstation-real-v2"
HAND_MOTOR_PHYSICAL = "physical"
HAND_MOTOR_HANDCORE_LEFT5 = "handcore_left5"
TASK_SCHEMA = "dexhand-task-v1"
WORKBENCH_SCHEMA = "dexhand-workbench-v1"
SCENE_FORMAT = "dexhand-scene-v1"
SCENE_BUNDLE_FORMAT = "dexhand-scene-bundle-v1"
AUTOPILOT_TASKS_SCHEMA = "dexhand-autopilot-tasks-v1"
AUTOPILOT_CONTROLS_SCHEMA = "dexhand-autopilot-controls-v1"
AUTOPILOT_FINGER_PADS_SCHEMA = "dexhand-autopilot-finger-pads-v1"
AUTOPILOT_PLAY_POSES_SCHEMA = "dexhand-autopilot-play-poses-v2"
FREE_POSTURES_SCHEMA = "xgp-free-postures-v1"
FREE_PRIMITIVES_SCHEMA = "xgp-free-primitives-v1"
FREE_PRIMITIVES_TIMING_SCHEMA = "xgp-free-primitives-v2"
MASTER_RANGE_SCHEMA = "dexhand-master-range-reference-v1"
REAL_ROBOT_CALIBRATION_SCHEMA = "dexhand-real-robot-calibration-v2"
TELEOP_CALIBRATION_SCHEMA = "dexhand-teleop-calibration-v2"
TAKEOVER_SCHEMA = "dexhand-takeover-v3"
WORKSPACE_LIMITS_SCHEMA = "dexhand-workspace-limits-v1"
ROLLOUT_SCHEMA = "dexstation-rollout-v1"
ROLLOUT_CERTIFICATE_SCHEMA = "dexstation-rollout-certificate-v1"
GAMEPAD_RECORDING_FORMAT = "xbox-gamepad-rec-v1"
CUBE_RECORDING_FORMAT = "tabletop-cube-grasp-rec-v1"
GLOVE_RECORDING_FORMAT = "manus-cdr-jsonl-v1"
SDL3_LAYOUT_ID = "sdl3-gamepad-core-v1"
XINPUT_LAYOUT_ID = "xinput-normalized-v1"
SOLID_METRIC = "solid-v1"
ARM_MAPPING_VERSION = "rokae-target-map-snapshot-20261014-v1"
STATION_BASELINE_VERSION = "station-factory-baseline-v2"
STATION_APPEARANCE_V1 = "station-v1"
STATION_APPEARANCE_V2 = "station-v2"

# Draft benchmark serialization contracts; owner review is pending.
BENCHMARK_TASK_SCHEMA = "gamepad-task-draft-b0"
BENCHMARK_REVELATION_SCHEMA = "gamepad-revelation-draft-b0"
BENCHMARK_SCORE_REPORT_SCHEMA = "gamepad-score-report-draft-b0"
BENCHMARK_SIGNAL_INTERPRETATION_PROFILE = "xinput-reference-8way-draft-v1"

# BEGIN benchmark draft identifiers pending freeze (B4)
BENCHMARK_OWNER_SCORING_PROFILE = "owner-same-group-draft-v1"
BENCHMARK_ALL_FALSE_SCORING_PROFILE = "all-false-draft-v1"
BENCHMARK_SAME_GROUP_POLICY = "same-group-only-v1"
BENCHMARK_ALL_FALSE_POLICY = "all-press-post-false-v1"
BENCHMARK_SCORER_VERSION = "benchmark-scorer-draft-v1"
BENCHMARK_GENERATOR_VERSION = "gamepad-grammar-draft-v1"
BENCHMARK_LEGACY_CLOCK_VERSION = "legacy-clock-v1"
BENCHMARK_O1_PROFILE = "o1-draft-v1"
BENCHMARK_O2_PROFILE = "o2-draft-v1"
BENCHMARK_O3_PROFILE = "o3-draft-v1"
BENCHMARK_O4_PROFILE = "o4-draft-v1"
BENCHMARK_O5_PROFILE = "o5-draft-v1"
BENCHMARK_O6_PROFILE = "o6-draft-v1"
BENCHMARK_O7_PROFILE = "o7-draft-v1"
BENCHMARK_O8_PROFILE = "o8-draft-v1"
BENCHMARK_O9_PROFILE = "o9-draft-v1"
BENCHMARK_O10_PROFILE = "o10-draft-v1"
BENCHMARK_O11_PROFILE = "o11-draft-v1"
BENCHMARK_OFFLINE_REPORT_PROFILE = "offline-report-draft-v1"
BENCHMARK_INVENTORY_VERSION = "sdl3-core-inventory-draft-v1"
BENCHMARK_SYNTHETIC_SIGNAL_PROFILE = "synthetic-signal-defaults-v1"
BENCHMARK_TIERS_PRE_RULING2_PROFILE = "owner-same-group-tiers-pre-ruling2-v1"
BENCHMARK_TIERS_PROFILE = "owner-same-group-tiers-v1"
BENCHMARK_FROZEN_CANDIDATE_V1_PROFILE = "owner-same-group-frozen-candidate-v1"
BENCHMARK_FROZEN_CANDIDATE_V2_PROFILE = "owner-same-group-frozen-candidate-v2"
BENCHMARK_FREEZE_CANDIDATE_V1 = "gamepad-benchmark-freeze-candidate-v1"
BENCHMARK_FREEZE_CANDIDATE_V2 = "gamepad-benchmark-freeze-candidate-v2"
BENCHMARK_O1_TIERS_V1_PROFILE = "o1-tiers-v1"
BENCHMARK_O1_TIERS_V2_PROFILE = "o1-tiers-v2"
BENCHMARK_O1_FREEZE_CANDIDATE_V1_PROFILE = "o1-freeze-candidate-v1"
BENCHMARK_O1_FREEZE_CANDIDATE_V2_PROFILE = "o1-freeze-candidate-v2"
BENCHMARK_O3_FREEZE_CANDIDATE_PROFILE = "o3-freeze-candidate-v1"
BENCHMARK_O5_FREEZE_CANDIDATE_PROFILE = "o5-freeze-candidate-v1"
BENCHMARK_O9_FREEZE_CANDIDATE_PROFILE = "o9-freeze-candidate-v1"
BENCHMARK_HOLD_LIFE_POLICY = "stepmania-life-v1"
BENCHMARK_HOLD_PHYSICAL_POLICY = "physical-every-sample-v1"
BENCHMARK_SCHEDULE_CI_METHOD = "two-sided-hoeffding-independent-schedule-means-v1"
# END benchmark draft identifiers pending freeze (B4)

GAMEPAD_CHANNEL_KIND = "gamepad_sdl3_core_v1"
BENCHMARK_RUNNER_VERSION = "benchmark-runner-draft-v1"
BENCHMARK_PHYSICAL_FORMAT = "benchmark-physical-draft-v1"
BENCHMARK_SELF_DISTANCE_FORMAT = "benchmark-self-distance-draft-v1"
SDL3_LAYOUT_V2_ID = "sdl3-gamepad-core-v2"
QTE_DEV_PROFILE = "qte-v1-dev"
QTE_PROFILE = "qte-v1"
QTE_SESSION_PROFILE = "qte-v2"
QTE_DEFAULT_PROFILE = "qte-v3"
QTE_DECISION_POINT_SPACING = "decision_point"
QTE_REQUIREMENT_END_SPACING = "requirement_end"
QTE_GENERATOR_VERSION = "qte-generator-v1"
QTE_LEGACY_VERSION = "qte-legacy-actuation-v1"
QTE_SCORE_VERSION = "qte-score-v2"
QTE_RUNNER_VERSION = "qte-runner-v1"
QTE_STATS_VERSION = "qte-stats-v1"
LEROBOT_CODEBASE_VERSION = "v3.0"
WORKBENCH_MANIFEST_VERSION = 1
MOTION_PROFILE_VERSION = 2
MOTION_SNAPSHOT_VERSION = 2
CONTROLLER_SNAPSHOT_VERSION = 2
SAPIEN_SNAPSHOT_VERSION = 2
MUJOCO_SNAPSHOT_VERSION = 2
TAKEOVER_SNAPSHOT_VERSION = 1

API_VERSION = 1
API_PREFIX = "/api/v1"

# Include format, signal-layout, mapping, appearance and interface identifiers in
# one inventory, including versions carried only by declarative JSON assets.
VERSIONS = {
    "benchmark_runner": BENCHMARK_RUNNER_VERSION,
    "benchmark_physical": BENCHMARK_PHYSICAL_FORMAT,
    "benchmark_self_distance": BENCHMARK_SELF_DISTANCE_FORMAT,
    "sdl3_layout_v2": SDL3_LAYOUT_V2_ID,
    "xgp_physical_device": "xgp-physical-device-v1",
    "qte_dev_profile": QTE_DEV_PROFILE,
    "qte_profile": QTE_PROFILE,
    "qte_session_profile": QTE_SESSION_PROFILE,
    "qte_default_profile": QTE_DEFAULT_PROFILE,
    "qte_decision_point_spacing": QTE_DECISION_POINT_SPACING,
    "qte_requirement_end_spacing": QTE_REQUIREMENT_END_SPACING,
    "qte_generator": QTE_GENERATOR_VERSION,
    "qte_legacy": QTE_LEGACY_VERSION,
    "qte_score": QTE_SCORE_VERSION,
    "qte_runner": QTE_RUNNER_VERSION,
    "qte_stats": QTE_STATS_VERSION,
    "episode": EPISODE_FORMAT,
    "video_episode_v3": FIRST_VIDEO_EPISODE_FORMAT,
    "png_episode": PNG_EPISODE_FORMAT,
    "legacy_episode": LEGACY_EPISODE_FORMAT,
    "workbench_recording": WORKBENCH_FORMAT,
    "task_recording": TASK_RECORDING_FORMAT,
    "real_recording": REAL_RECORDING_FORMAT,
    "legacy_real_recording": LEGACY_REAL_RECORDING_FORMAT,
    "task": TASK_SCHEMA,
    "workbench": WORKBENCH_SCHEMA,
    "scene": SCENE_FORMAT,
    "scene_bundle": SCENE_BUNDLE_FORMAT,
    "autopilot_tasks": AUTOPILOT_TASKS_SCHEMA,
    "autopilot_controls": AUTOPILOT_CONTROLS_SCHEMA,
    "autopilot_finger_pads": AUTOPILOT_FINGER_PADS_SCHEMA,
    "autopilot_play_poses": AUTOPILOT_PLAY_POSES_SCHEMA,
    "free_postures": FREE_POSTURES_SCHEMA,
    "free_primitives": FREE_PRIMITIVES_SCHEMA,
    "free_primitives_timing": FREE_PRIMITIVES_TIMING_SCHEMA,
    "master_range": MASTER_RANGE_SCHEMA,
    "real_robot_calibration": REAL_ROBOT_CALIBRATION_SCHEMA,
    "teleop_calibration": TELEOP_CALIBRATION_SCHEMA,
    "takeover": TAKEOVER_SCHEMA,
    "workspace_limits": WORKSPACE_LIMITS_SCHEMA,
    "rollout": ROLLOUT_SCHEMA,
    "rollout_certificate": ROLLOUT_CERTIFICATE_SCHEMA,
    "gamepad_recording": GAMEPAD_RECORDING_FORMAT,
    "cube_recording": CUBE_RECORDING_FORMAT,
    "glove_recording": GLOVE_RECORDING_FORMAT,
    "sdl3_layout": SDL3_LAYOUT_ID,
    "xinput_layout": XINPUT_LAYOUT_ID,
    "solid_metric": SOLID_METRIC,
    "arm_mapping": ARM_MAPPING_VERSION,
    "station_baseline": STATION_BASELINE_VERSION,
    "station_appearance_v1": STATION_APPEARANCE_V1,
    "station_appearance_v2": STATION_APPEARANCE_V2,
    "gamepad_channel": GAMEPAD_CHANNEL_KIND,
    "lerobot_codebase": LEROBOT_CODEBASE_VERSION,
    "workbench_manifest": WORKBENCH_MANIFEST_VERSION,
    "motion_profile": MOTION_PROFILE_VERSION,
    "motion_snapshot": MOTION_SNAPSHOT_VERSION,
    "controller_snapshot": CONTROLLER_SNAPSHOT_VERSION,
    "sapien_snapshot": SAPIEN_SNAPSHOT_VERSION,
    "mujoco_snapshot": MUJOCO_SNAPSHOT_VERSION,
    "takeover_snapshot": TAKEOVER_SNAPSHOT_VERSION,
    "task_plugin_api": API_VERSION,
    "http_api": API_PREFIX,
    "benchmark_task": BENCHMARK_TASK_SCHEMA,
    "benchmark_revelation": BENCHMARK_REVELATION_SCHEMA,
    "benchmark_score_report": BENCHMARK_SCORE_REPORT_SCHEMA,
    "benchmark_signal_interpretation": BENCHMARK_SIGNAL_INTERPRETATION_PROFILE,
    # BEGIN benchmark draft identifiers pending freeze (B4)
    "benchmark_owner_scoring_profile": BENCHMARK_OWNER_SCORING_PROFILE,
    "benchmark_all_false_scoring_profile": BENCHMARK_ALL_FALSE_SCORING_PROFILE,
    "benchmark_same_group_policy": BENCHMARK_SAME_GROUP_POLICY,
    "benchmark_all_false_policy": BENCHMARK_ALL_FALSE_POLICY,
    "benchmark_scorer": BENCHMARK_SCORER_VERSION,
    "benchmark_generator": BENCHMARK_GENERATOR_VERSION,
    "benchmark_legacy_clock": BENCHMARK_LEGACY_CLOCK_VERSION,
    "benchmark_o1_profile": BENCHMARK_O1_PROFILE,
    "benchmark_o2_profile": BENCHMARK_O2_PROFILE,
    "benchmark_o3_profile": BENCHMARK_O3_PROFILE,
    "benchmark_o4_profile": BENCHMARK_O4_PROFILE,
    "benchmark_o5_profile": BENCHMARK_O5_PROFILE,
    "benchmark_o6_profile": BENCHMARK_O6_PROFILE,
    "benchmark_o7_profile": BENCHMARK_O7_PROFILE,
    "benchmark_o8_profile": BENCHMARK_O8_PROFILE,
    "benchmark_o9_profile": BENCHMARK_O9_PROFILE,
    "benchmark_o10_profile": BENCHMARK_O10_PROFILE,
    "benchmark_o11_profile": BENCHMARK_O11_PROFILE,
    "benchmark_offline_report_profile": BENCHMARK_OFFLINE_REPORT_PROFILE,
    "benchmark_inventory": BENCHMARK_INVENTORY_VERSION,
    "benchmark_synthetic_signal_profile": BENCHMARK_SYNTHETIC_SIGNAL_PROFILE,
    "benchmark_tiers_pre_ruling2_profile": BENCHMARK_TIERS_PRE_RULING2_PROFILE,
    "benchmark_tiers_profile": BENCHMARK_TIERS_PROFILE,
    "benchmark_frozen_candidate_v1_profile": BENCHMARK_FROZEN_CANDIDATE_V1_PROFILE,
    "benchmark_frozen_candidate_v2_profile": BENCHMARK_FROZEN_CANDIDATE_V2_PROFILE,
    "benchmark_freeze_candidate_v1": BENCHMARK_FREEZE_CANDIDATE_V1,
    "benchmark_freeze_candidate_v2": BENCHMARK_FREEZE_CANDIDATE_V2,
    "benchmark_o1_tiers_v1_profile": BENCHMARK_O1_TIERS_V1_PROFILE,
    "benchmark_o1_tiers_v2_profile": BENCHMARK_O1_TIERS_V2_PROFILE,
    "benchmark_o1_freeze_candidate_v1_profile": BENCHMARK_O1_FREEZE_CANDIDATE_V1_PROFILE,
    "benchmark_o1_freeze_candidate_v2_profile": BENCHMARK_O1_FREEZE_CANDIDATE_V2_PROFILE,
    "benchmark_o3_freeze_candidate_profile": BENCHMARK_O3_FREEZE_CANDIDATE_PROFILE,
    "benchmark_o5_freeze_candidate_profile": BENCHMARK_O5_FREEZE_CANDIDATE_PROFILE,
    "benchmark_o9_freeze_candidate_profile": BENCHMARK_O9_FREEZE_CANDIDATE_PROFILE,
    "benchmark_hold_life_policy": BENCHMARK_HOLD_LIFE_POLICY,
    "benchmark_hold_physical_policy": BENCHMARK_HOLD_PHYSICAL_POLICY,
    "benchmark_schedule_ci_method": BENCHMARK_SCHEDULE_CI_METHOD,
    # END benchmark draft identifiers pending freeze (B4)
}
