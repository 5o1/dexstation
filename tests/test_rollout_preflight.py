"""Certified preflight semantics, using controlled workspace verdicts."""
from pathlib import Path

import pytest

from dexstation.contracts.limits import AngularViolation, LimitReport, SpatialViolation
from dexstation.control.joint_motion import load_profile
from dexstation.control.rollout_preflight import RolloutError, assess_deadband, compile_rollout
from dexstation.runtime.rollouts import RolloutStore, validate_submission
from helpers import spec


class FacingFixture:
    parameters = {'angular': {'azimuth': {'margin_deg': 1},
                             'elevation': {'max_up_deg': 45, 'margin_deg': 1}}}

    def __init__(self, *, table=False):
        self.table = table
        self.references = 0

    def check(self, arms, hands):
        self.references += 1
        q = arms['right'][0]
        facing = [AngularViolation('right', 'J3', -136, 0, 'azimuth'),
                  AngularViolation('right', 'J4', -133, 0, 'azimuth')] if q < .2 else []
        table = [SpatialViolation('right', 'link4', 'table', -.002)] if self.table and .08 < q < .12 else []
        return LimitReport(not (facing or table), table, facing,
                           {side: [True] * 7 for side in arms},
                           {'left': (-85.3, 88.1), 'right': (-85.3, 88.1)})


def submission(right=.3):
    q0 = {'left_arm': [0.] * 7, 'right_arm': [0.] * 7}
    return {'start_pose_rad': q0,
            'rollout': {'schema': 'dexstation-rollout-v1', 'time_base': 'relative_ms', 'arm_units': 'rad',
                        'duration_ms': 2000, 'segments': [
                {'start_ms': 0, 'left_arm': [0.] * 7, 'right_arm': [right, 0., 0., 0., 0., 0., 0.],
                 'label': 'hold 07'}]}}


def certify(values, limits):
    from types import SimpleNamespace
    rollout, start, _, _ = validate_submission(values)
    return compile_rollout(rollout, start, scene=SimpleNamespace(spec=spec()), limits=limits,
                           profile=load_profile('station'), settle_margin_ms=200, band_deg=.01)


def test_facing_at_reported_rest_is_informational_for_path():
    limits = FacingFixture()
    arrivals, warnings, facing = certify(submission(), limits)
    assert len(arrivals) == 1 and arrivals[0]['right_arm'] + 200 < 2000
    assert warnings == []
    first, = facing
    assert first['facing_outside_refs'] > 0
    assert first['first_tick'] == 0 < first['last_tick']
    assert first['worst']['side'] == 'right'
    assert first['worst']['joint'] == 'J3'
    assert first['worst']['azimuth_deg'] == -136
    assert limits.references == 2002  # seed, target and every 1 ms reference


def test_outside_facing_target_is_refused():
    with pytest.raises(RolloutError) as exc:
        certify(submission(right=.15), FacingFixture())
    assert exc.value.code == 'rollout_workspace_limit'
    assert exc.value.details['reason'] == 'azimuth'


def test_table_collision_between_clear_references_is_refused():
    values = submission()
    # Both endpoints satisfy the angular predicate. The two-joint transition
    # passes the dip in the table while endpoints remain spatially clear.
    limits = FacingFixture(table=True)
    original = limits.check
    def spatial_only(arms, hands):
        report = original(arms, hands)
        report.angular.clear()
        report.ok = not report.spatial
        return report
    limits.check = spatial_only
    with pytest.raises(RolloutError) as exc:
        certify(values, limits)
    assert exc.value.details['reason'] == 'spatial clearance'
    assert exc.value.details['tick'] > 0


@pytest.mark.parametrize('degrees,decision', [
    (0, 'hold'), (.30, 'held_below_deadband'), (.49, 'rollout_deadband_ambiguous'),
    (.495, 'rollout_deadband_ambiguous'), (.499, 'rollout_deadband_ambiguous'),
    (.50, 'rollout_deadband_ambiguous'), (.501, 'rollout_deadband_ambiguous'),
    (.505, 'rollout_deadband_ambiguous'), (.51, 'rollout_deadband_ambiguous'), (.6, 'move'),
])
def test_native_deadband_at_inclusive_edges(degrees, decision):
    from math import radians
    last = [.04, -.12, 0., 0., 0., 0., 0.]
    goal = [last[0], last[1]+radians(degrees), *last[2:]]
    result = assess_deadband(goal, last, .5, .01)
    assert result.decision == decision
    if degrees:
        assert result.joint == 2


def test_rollout_rejects_hands_and_nonincreasing_starts():
    values = submission()
    values['rollout']['segments'][0]['left_hand'] = [0] * 20
    with pytest.raises(ValueError, match='left_hand'):
        validate_submission(values)
    values = submission()
    values['rollout']['segments'] *= 2
    with pytest.raises(ValueError, match='strictly increase'):
        validate_submission(values)


def test_unknown_certificate_is_rejected(tmp_path):
    fresh = RolloutStore(Path(tmp_path))
    with pytest.raises(RolloutError) as exc:
        fresh.open('a' * 32, None, {})
    assert exc.value.code == 'certificate_unknown'


def test_http_preflight_preview_and_duplicate_key_refusal(tmp_path, monkeypatch):
    import asyncio
    from types import SimpleNamespace
    from aiohttp.test_utils import TestClient, TestServer
    from dexstation.runtime import rollouts
    from dexstation.server.app import SessionManager, make_app
    from dexstation.server.handlers.state import APP_STATE
    from helpers import ROOT, golden_scene

    async def exercise():
        golden_scene(ROOT / 'src/dexstation/task_plugins/empty/data/task.json', tmp_path, monkeypatch)
        manager = SessionManager(tmp_path / 'sessions', default_values={'task': 'empty'})
        app = make_app(manager, managed=False)
        state = app[APP_STATE]
        identity = dict(public_git_commit='a'*40, private_git_commit='b'*40,
                        workspace_sha256='c'*64, motion_sha256='d'*64)
        scene = SimpleNamespace(spec=spec(), task={'id': 'empty'}, frozen={'seed': None},
                                identity={'workbench': {'name': 'ar5_08_g20_bench_bimanual'}})
        inputs = rollouts.RolloutInputs(scene, FacingFixture(), load_profile('station'),
                                        200, .01, identity)
        monkeypatch.setattr(rollouts, 'resolve_rollout_inputs', lambda *args: inputs)
        state.startup_code = {'git_commit': 'a'*40, 'private': {'git_commit': 'b'*40}}
        received = []

        async def start(options, *, rollout):
            manager.output = tmp_path/'sessions'/'empty'/'preview-test'
            received.append((options, rollout.certificate))

        monkeypatch.setattr(manager, 'start', start)
        headers={'X-Dexstation-Client': 'tests'}
        async with TestClient(TestServer(app), headers=headers) as client:
            bad = await client.post('/api/v1/rollouts/preflight', data='{"rollout":{},"rollout":{}}',
                                    headers={'Content-Type': 'application/json'})
            assert bad.status == 400 and 'Duplicate' in (await bad.json())['message']
            accepted = await client.post('/api/v1/rollouts/preflight', json=submission())
            assert accepted.status == 202
            job = await accepted.json()
            for _ in range(150):
                async with client.get('/api/v1/rollouts/preflight/'+job['preflight_id']) as reply:
                    job = await reply.json()
                if job['status'] in ('certified','failed'):
                    break
                await asyncio.sleep(.01)
            assert job['status'] == 'certified', job.get('error')
            assert job['facing'][0]['facing_outside_refs'] > 0
            certificate = job['certificate']
            body = {'certificate_id': certificate['certificate_id']}
            state.rollouts = RolloutStore(tmp_path / 'sessions')
            result = await client.post('/api/v1/rollouts/preview', json=body)
            assert result.status == 202
            assert received[0][0]['clock'] == 'realtime'
            assert received[0][1] == certificate
            refused = await client.post('/api/v1/rollouts/execute', json=body)
            assert refused.status == 409
            assert (state.rollouts.root / certificate['certificate_id'] / 'certificate.json').is_file()

    asyncio.run(exercise())


def test_builtin_empty_task_resolves_preflight_inputs(tmp_path, monkeypatch):
    from types import SimpleNamespace
    import dexstation.runtime.controller as controller
    from dexstation.runtime.rollouts import resolve_rollout_inputs
    from helpers import ROOT, golden_scene

    golden_scene(ROOT / 'src/dexstation/task_plugins/empty/data/task.json', tmp_path, monkeypatch)
    limits = SimpleNamespace(spatial_enabled=True, angular_enabled=True, checks_hands=False, robot_pairs=False,
                             parameters={}, field=SimpleNamespace(path=tmp_path / 'distance.npy'))
    monkeypatch.setattr(controller, 'load_control_limits', lambda scene: (limits, {}))
    services = SimpleNamespace(rollout_writer_settings=lambda scene: {
        'speed_deg_s': 40., 'ramp_s': 1., 'deadband_deg': .5})
    inputs = resolve_rollout_inputs(services, {'git_commit': 'a' * 40, 'private': {'git_commit': 'b' * 40}},
                                    'empty', None)
    assert inputs.scene.task['id'] == 'empty'
    assert inputs.profile['arm']['filter_hz'] == 100.


@pytest.mark.parametrize('direction', [1, -1])
def test_spatial_escape_is_informational_and_deeper_penetration_is_refused(direction):
    class Clearance(FacingFixture):
        reference_positions = []

        def check(self, arms, hands):
            q = arms['right'][0]
            self.reference_positions.append(q)
            distance = q - .07 if direction == 1 else -.01 - q
            self.references += 1
            # Keep the issued endpoint clear so this isolates reference checks.
            spatial = [SpatialViolation('right', 'link4', 'table', distance)] if q < .2 and distance < 0 else []
            return LimitReport(not spatial, spatial, [], {side: [True]*7 for side in arms}, {})

    limits = Clearance()
    if direction == -1:
        with pytest.raises(RolloutError) as exc:
            certify(submission(), limits)
        assert limits.reference_positions[:2] == [0., .3]
        assert limits.reference_positions[-1] > 0
        assert exc.value.details['reason'] == 'spatial clearance'
    else:
        _, warnings, summaries = certify(submission(), limits)
        assert any(w['code'] == 'rollout_start_spatial' and w['severity'] == 'info' for w in warnings)
        assert summaries[0]['spatial_outside_refs'] > 0
        assert limits.references == 2002


def test_short_segment_certifies_and_warns_when_goal_never_arrives():
    values = submission()
    values['rollout']['duration_ms'] = 20
    arrivals, warnings, _ = certify(values, FacingFixture())
    assert arrivals == [dict(left_arm=0, right_arm=None)]
    assert {w['side'] for w in warnings if w['code'] == 'rollout_settle_margin'} == {'left', 'right'}


def test_measured_recertification_uses_same_preflight_and_checks_measured_hold(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from dexstation.runtime import rollouts

    identity = dict(public_git_commit='a'*40, private_git_commit='b'*40,
                    workspace_sha256='c'*64, motion_sha256='d'*64)
    scene = SimpleNamespace(spec=spec(), task={'id':'empty'}, frozen={'seed': 1})
    limits = FacingFixture()
    observed = []
    check = limits.check

    def observe(arms, hands):
        observed.append(arms['left'][0])
        return check(arms, hands)

    limits.check = observe
    inputs = rollouts.RolloutInputs(scene, limits, load_profile('station'), 200, .01, identity)
    monkeypatch.setattr(rollouts, 'resolve_rollout_inputs', lambda *args: inputs)
    code = {'git_commit': 'a'*40, 'private': {'git_commit': 'b'*40}}
    store = RolloutStore(tmp_path)
    cert, _, _ = store.compile(validate_submission(submission()), None, code, lambda n: None)
    original = RolloutStore(tmp_path).open(cert['certificate_id'], None, code)
    observed.clear()
    measured = {'right_arm': [.04]+[0.]*6, 'left_arm': [.08]+[0.]*6}
    recertified, warnings, facing = original.recertify(measured, ('right_arm',), limits)
    assert recertified.id != original.id
    assert recertified.certificate['start_pose_rad'] == measured
    assert observed == [.08]*2002
    direct = dict(rollout=recertified.rollout, start_pose_rad=measured, seed=1)
    fresh, fresh_warnings, fresh_facing = store.compile(validate_submission(direct), None, code, lambda n: None)
    for key in fresh.keys() - {'certificate_id', 'created_wall_time_ns'}:
        assert recertified.certificate[key] == fresh[key]
    assert (warnings, facing) == (fresh_warnings, fresh_facing)
    assert RolloutStore(tmp_path).open(recertified.id, None, code).certificate == recertified.certificate
    for changed in (dict(code, git_commit='e'*40), dict(code, private={'git_commit': 'e'*40})):
        with pytest.raises(RolloutError, match='running control build'):
            RolloutStore(tmp_path).open(recertified.id, None, changed)
