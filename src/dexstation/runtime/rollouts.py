"""Platform-owned rollout documents, effective settings and certificate storage."""
from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
import tempfile
import time
from uuid import uuid4

from dexstation.config.defaults import DEFAULT_WORKBENCH
from dexstation.config.site import site_value
from dexstation.contracts.validation import _validate
from dexstation.contracts.versions import ROLLOUT_CERTIFICATE_SCHEMA
from dexstation.control.rollout_preflight import (
    ARMS, DEFAULT_BAND_DEG, DEFAULT_SETTLE_MS, DEFAULT_START_TOLERANCE_DEG,
    RolloutError, compile_rollout, deadband_plan,
)

SCHEMAS = Path(__file__).parents[1] / 'contracts/schemas'
CAMERAS = ('camera_3', 'cam_2_1')


def canonical_json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False,
                      allow_nan=False).encode()


def digest(value):
    return sha256(canonical_json(value)).hexdigest()


def validate_submission(values):
    if set(values) - {'rollout', 'start_pose_rad', 'task', 'seed'}:
        raise ValueError('Unexpected preflight field.')
    rollout = values['rollout']
    schema = json.loads((SCHEMAS / 'rollout.schema.json').read_text())
    _validate(rollout, schema)
    segments = rollout['segments']
    times = [segment['start_ms'] for segment in segments]
    if times[0] != 0 or any(b <= a for a, b in zip(times, times[1:])) or times[-1] >= rollout['duration_ms']:
        raise ValueError('Segment starts must begin at zero, strictly increase, and precede duration_ms.')
    if any(len(segment.get('label', '')) > 128 for segment in segments):
        raise ValueError('Segment labels must contain at most 128 characters.')
    seed_pose = values['start_pose_rad']
    certificate_schema = json.loads((SCHEMAS / 'rollout-certificate.schema.json').read_text())
    _validate(seed_pose, {'$ref': '#/$defs/arms'}, certificate_schema, 'start_pose_rad')
    task = values.get('task', 'empty')
    seed = values.get('seed')
    if not isinstance(task, str) or not task.isidentifier() or seed is not None and (type(seed) is not int or seed < 0):
        raise ValueError('Expected a declared task ID and an optional nonnegative seed.')
    # Normalize all user joint numbers as binary64 radians before hashing and execution.
    for row in [seed_pose, *segments]:
        for part in ARMS:
            row[part] = [float(q) if q else 0. for q in row[part]]
    return rollout, seed_pose, task, seed


@dataclass
class RolloutInputs:
    scene: object
    limits: object
    profile: dict
    settle_ms: int
    band_deg: float
    tolerance_rad: dict
    identity: dict


@dataclass
class VerifiedRollout:
    rollout: dict
    certificate: dict
    profile: dict
    scene: object
    settle_ms: int
    band_deg: float

    @property
    def id(self):
        return self.certificate['certificate_id']

    def check_pose(self, measured):
        nominal = self.certificate['start_pose_rad']
        for part in ARMS:
            values = measured.get(part)
            if values is None or len(values) != 7 or not all(math.isfinite(q) for q in values):
                raise RolloutError('start_pose_unavailable', f'{part}: no fresh stationary measurement.')
            for joint, (actual, requested, limit) in enumerate(zip(
                    values, nominal[part], self.certificate['start_tolerance_rad'][part], strict=True), 1):
                if abs(actual - requested) > limit:
                    raise RolloutError('start_pose_mismatch',
                        f'{part} J{joint} differs from the certified start by {math.degrees(abs(actual-requested)):.5f}°; '
                        f'tolerance is {math.degrees(limit):.5f}°.')
        # A start inside the position tolerance can still straddle the first
        # native target's deadband. Verify the same effective goal sequence.
        threshold = self.profile['arm']['deadband_deg']
        def effective(start):
            return deadband_plan(self.rollout, start, threshold, self.band_deg)[0]
        nominal_goals = effective(nominal)
        try:
            measured_goals = effective(measured)
        except RolloutError as exc:
            raise RolloutError('start_pose_mismatch',
                f'The measured start makes writer admission ambiguous. {exc}') from exc
        for segment, (reference, actual) in enumerate(zip(nominal_goals, measured_goals, strict=True)):
            for part in ARMS:
                a, b = reference[part], actual[part]
                if a != b and (a != nominal[part] or b != measured[part]):
                    raise RolloutError('start_pose_mismatch',
                        f'Segment {segment}, {part}: the measured start changes writer deadband admission.')


def resolve_rollout_inputs(services, code, task, seed):
    from dexstation.control.joint_motion import load_profile
    from dexstation.runtime.controller import CollectionOptions, compose_options, load_control_limits

    if services.rollout_writer_settings is None:
        raise RolloutError('rollout_hardware_unqualified', 'The station writer settings are unavailable.')
    scene = compose_options(CollectionOptions('sapien', 'replay', Path('.'), None, task=task, seed=seed,
        workbench=site_value('real_robot.workbench', DEFAULT_WORKBENCH)))
    if scene.task['id'] != task:
        raise ValueError('Select a declared task.')
    if any(offset != 0 for angles in scene.calibration['real_robot']['arm'].values() for offset in angles):
        raise RolloutError('rollout_hardware_unqualified', 'Certified replay requires the measured-mount arm convention.')
    limits, _ = load_control_limits(scene)
    if not limits or not limits.spatial_enabled or not limits.angular_enabled or limits.checks_hands or limits.robot_pairs:
        raise RolloutError('rollout_hardware_unqualified', 'Certified replay needs the arm-only spatial and facing guard.')

    settings = services.rollout_writer_settings(scene)
    profile = load_profile('station')
    profile['arm'].update(max_speed_deg_s=settings['speed_deg_s'], speed_ramp_s=settings['ramp_s'],
                          deadband_deg=settings['deadband_deg'])
    if not 0 < profile['arm']['max_speed_deg_s'] <= 40:
        raise RolloutError('rollout_hardware_unqualified', 'The writer speed must be at most 40°/s.')
    profile = load_profile(profile)
    settle = site_value('real_robot.rollouts.settle_margin_ms', DEFAULT_SETTLE_MS)
    band = site_value('real_robot.rollouts.deadband_ambiguity_band_deg', DEFAULT_BAND_DEG)
    tolerance = site_value('real_robot.rollouts.start_tolerance_deg', DEFAULT_START_TOLERANCE_DEG)
    if type(settle) is not int or settle < 200 or not 0 < band < settings['deadband_deg'] or not 0 < tolerance <= .03:
        raise ValueError('Invalid rollout settle margin, deadband ambiguity band, or start tolerance.')
    tolerance_rad = {part: [math.radians(tolerance)] * 7 for part in ARMS}
    public, private = code.get('git_commit'), code.get('private', {}).get('git_commit')
    if not public or not private:
        raise RolloutError('rollout_hardware_unqualified', 'The running public and private commits are required.')
    identity = dict(public_git_commit=public, private_git_commit=private,
        workspace_sha256=digest(dict(scene_sha256=scene.identity['scene_sha256'],
            guard=limits.parameters, keep_out=scene.task['keep_out'], field=limits.field.path.stem)),
        motion_sha256=digest(dict(profile=profile, writer=settings, settle_margin_ms=settle,
            deadband_ambiguity_band_deg=band, start_tolerance_rad=tolerance_rad)))
    return RolloutInputs(scene, limits, profile, settle, band, tolerance_rad, identity)


class RolloutStore:
    def __init__(self, root):
        self.root = root / 'rollouts'
        self.jobs = {}
        self.lookup = {}
        self.tasks = set()

    def compile(self, values, services, code, update):
        rollout, start, task, seed = values
        inputs = resolve_rollout_inputs(services, code, task, seed)
        arrivals, warnings, facing = compile_rollout(rollout, start, scene=inputs.scene, limits=inputs.limits,
            profile=inputs.profile, settle_margin_ms=inputs.settle_ms, band_deg=inputs.band_deg, progress=update)
        identifier = uuid4().hex
        certificate = dict(schema=ROLLOUT_CERTIFICATE_SCHEMA, certificate_id=identifier,
            created_wall_time_ns=time.time_ns(), rollout_sha256=digest(rollout), **inputs.identity,
            start_pose_rad=start, start_tolerance_rad=inputs.tolerance_rad, ticks=rollout['duration_ms'],
            scope='arm-path-spatial-and-joints-target-facing', segment_arrivals_ms=arrivals)
        _validate(certificate, json.loads((SCHEMAS / 'rollout-certificate.schema.json').read_text()))
        self.root.mkdir(mode=0o700, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='.bundle-', dir=self.root) as staging:
            bundle = Path(staging) / 'bundle'
            bundle.mkdir()
            for name, value in (('rollout', rollout), ('certificate', certificate)):
                (bundle / (name + '.json')).write_bytes(canonical_json(value) + b'\n')
            bundle.rename(self.root / identifier)
        return certificate, warnings, facing, (task, inputs.scene.frozen['seed'], digest(certificate))

    def open(self, identifier, services, code):
        if not isinstance(identifier, str) or identifier not in self.lookup:
            raise RolloutError('certificate_unknown', 'This service instance cannot find that certificate. Run preflight again.')
        task, seed, expected = self.lookup[identifier]
        bundle = self.root / identifier
        try:
            certificate = json.loads((bundle / 'certificate.json').read_text())
            rollout = json.loads((bundle / 'rollout.json').read_text())
            valid = digest(certificate) == expected and digest(rollout) == certificate['rollout_sha256']
        except (OSError, ValueError, KeyError) as exc:
            raise RolloutError('certificate_stale', 'The rollout bundle is unavailable. Run preflight again.') from exc
        inputs = resolve_rollout_inputs(services, code, task, seed)
        if not valid or any(certificate[key] != value for key, value in inputs.identity.items()):
            raise RolloutError('certificate_stale', 'The rollout, workspace, or running control build differs. Run preflight again.')
        return VerifiedRollout(rollout, certificate, inputs.profile, inputs.scene, inputs.settle_ms, inputs.band_deg)
