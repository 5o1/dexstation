"""Platform-owned rollout documents, effective settings and certificate storage."""
from dataclasses import dataclass, replace
from hashlib import sha256
import json
import re
from pathlib import Path
import tempfile
import time
from uuid import uuid4

from dexstation.config.defaults import DEFAULT_WORKBENCH
from dexstation.config.site import site_value
from dexstation.contracts.validation import _validate
from dexstation.contracts.versions import ROLLOUT_CERTIFICATE_SCHEMA
from dexstation.control.rollout_preflight import (
    ARMS, DEFAULT_BAND_DEG, DEFAULT_SETTLE_MS, RolloutError, checked_rollout_ticks, compile_rollout,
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
    if rollout.get('interpolation') == 'arm_init' and len(segments) != 1:
        raise ValueError('Arm init requires one synchronized segment.')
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
    identity: dict


@dataclass
class VerifiedRollout:
    rollout: dict
    certificate: dict
    inputs: RolloutInputs
    spool: Path
    cameras: tuple[str, ...] = ()

    @property
    def id(self):
        return self.certificate['certificate_id']

    @property
    def scene(self):
        return self.inputs.scene

    @property
    def profile(self):
        return self.inputs.profile

    @property
    def settle_ms(self):
        return self.inputs.settle_ms

    def recertify(self, measured, moving, limits):
        # A held arm keeps its measured pose throughout the path. The sparse
        # goals for moving arms retain their original values and start times.
        segments = [dict(segment, **{part: measured[part] for part in ARMS if part not in moving})
                    for segment in self.rollout['segments']]
        plan = dict(self.rollout, segments=segments)
        if plan.get('interpolation') == 'arm_init':
            from dexstation.control.arm_init import arm_init_duration_ms
            plan['duration_ms'] = arm_init_duration_ms(self.scene.spec, measured, segments[0])
        rollout, start, task, _ = validate_submission(dict(
            rollout=plan, start_pose_rad=measured,
            task=self.scene.task['id']))
        certificate, warnings, facing = RolloutStore(self.spool).certify(
            rollout, start, task, replace(self.inputs, limits=limits))
        return replace(self, rollout=rollout, certificate=certificate), warnings, facing


def resolve_rollout_inputs(services, code, task, seed):
    from dexstation.control.joint_motion import load_profile
    from dexstation.runtime.controller import CollectionOptions, compose_options, load_control_limits

    if services.rollout_writer_settings is None:
        raise RolloutError('rollout_hardware_unqualified', 'The station writer settings are unavailable.')
    scene = compose_options(CollectionOptions('sapien', 'replay', Path('.'), None, task=task, seed=seed,
        workbench=site_value('real_robot.workbench', DEFAULT_WORKBENCH)), mode='real_robot')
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
    if type(settle) is not int or settle < 200 or not 0 < band < settings['deadband_deg']:
        raise ValueError('Invalid rollout settle margin or deadband ambiguity band.')
    public, private = code.get('git_commit'), code.get('private', {}).get('git_commit')
    if not public or not private:
        raise RolloutError('rollout_hardware_unqualified', 'The running public and private commits are required.')
    identity = dict(public_git_commit=public, private_git_commit=private,
        workspace_sha256=digest(dict(scene_sha256=scene.identity['scene_sha256'],
            guard=limits.parameters, keep_out=scene.task['keep_out'], field=limits.field.path.stem)),
        motion_sha256=digest(dict(profile=profile, writer=settings, settle_margin_ms=settle,
            deadband_ambiguity_band_deg=band)))
    return RolloutInputs(scene, limits, profile, settle, band, identity)


class RolloutStore:
    def __init__(self, root):
        self.root = root / 'rollouts'
        self.jobs = {}
        self.tasks = set()

    def compile(self, values, services, code, update):
        rollout, start, task, seed = values
        inputs = resolve_rollout_inputs(services, code, task, seed)
        return self.certify(rollout, start, task, inputs, update)

    def certify(self, rollout, start, task, inputs, update=lambda ticks: None):
        if rollout.get('interpolation') == 'arm_init':
            from dexstation.control.arm_init import arm_init_duration_ms
            duration = arm_init_duration_ms(inputs.scene.spec, start, rollout['segments'][0])
            if rollout['duration_ms'] != duration:
                raise RolloutError('invalid_rollout', 'Arm init duration must match the rated joint speeds.')
        arrivals, warnings, facing = compile_rollout(rollout, start, scene=inputs.scene, limits=inputs.limits,
            profile=inputs.profile, settle_margin_ms=inputs.settle_ms, band_deg=inputs.band_deg, progress=update)
        identifier = uuid4().hex
        certificate = dict(schema=ROLLOUT_CERTIFICATE_SCHEMA, certificate_id=identifier,
            created_wall_time_ns=time.time_ns(), rollout_sha256=digest(rollout), **inputs.identity,
            start_pose_rad=start, ticks=checked_rollout_ticks(rollout, inputs.settle_ms),
            scope='arm-path-spatial-and-joints-target-facing', segment_arrivals_ms=arrivals)
        _validate(certificate, json.loads((SCHEMAS / 'rollout-certificate.schema.json').read_text()))
        self.root.mkdir(mode=0o700, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='.bundle-', dir=self.root) as staging:
            bundle = Path(staging) / 'bundle'
            bundle.mkdir()
            entry = dict(task=task, seed=inputs.scene.frozen['seed'], certificate_sha256=digest(certificate))
            for name, value in (('rollout', rollout), ('certificate', certificate), ('entry', entry)):
                (bundle / (name + '.json')).write_bytes(canonical_json(value) + b'\n')
            bundle.rename(self.root / identifier)
        return certificate, warnings, facing

    def open(self, identifier, services, code):
        if not isinstance(identifier, str) or re.fullmatch(r'[0-9a-f]{32}', identifier) is None:
            raise RolloutError('certificate_unknown', 'This spool cannot find that certificate. Run preflight again.')
        bundle = self.root / identifier
        if not bundle.is_dir():
            raise RolloutError('certificate_unknown', 'This spool cannot find that certificate. Run preflight again.')
        try:
            entry = json.loads((bundle / 'entry.json').read_text())
            certificate = json.loads((bundle / 'certificate.json').read_text())
            rollout = json.loads((bundle / 'rollout.json').read_text())
            valid = (certificate['certificate_id'] == identifier
                     and digest(certificate) == entry['certificate_sha256']
                     and digest(rollout) == certificate['rollout_sha256'])
            task, seed = entry['task'], entry['seed']
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise RolloutError('certificate_stale', 'The rollout bundle is unavailable. Run preflight again.') from exc
        if (not valid or certificate.get('public_git_commit') != code.get('git_commit')
                or certificate.get('private_git_commit') != code.get('private', {}).get('git_commit')):
            raise RolloutError('certificate_stale', 'The rollout or running control build differs. Run preflight again.')
        inputs = resolve_rollout_inputs(services, code, task, seed)
        if any(certificate.get(key) != value for key, value in inputs.identity.items()):
            raise RolloutError('certificate_stale', 'The workspace or motion settings differ. Run preflight again.')
        return VerifiedRollout(rollout, certificate, replace(inputs, limits=None), self.root.parent)
