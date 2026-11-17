"""Owner-directed target-only constraints for the live workstation."""
import numpy as np
import pytest

from dexstation.control.commands import ArmCommand
from test_live_pose_control import scene, rig, feed


@pytest.mark.parametrize('target', [
    [.2, 0, 0, 0, 0, 0, 0],
    [.6, 0, 0, 0, 0, 0, 0],
    [1.5, .9, -1.2, .75, .3, -.6, .45],
], ids=['18cm', '53cm', 'far_start'])
def test_first_healthy_far_target_follows_without_path_checks(rig, target):
    feed(rig, target)
    commands = rig.gate.filter()
    row = rig.gate.decisions['left']
    assert row['state'] == 'following', row['reason']
    assert row['reason'] is None and row['release']
    arm = next(c for c in commands if isinstance(c, ArmCommand))
    assert arm.positions == tuple(np.radians(row['mapper']['output_q_deg']))
    assert rig.gate.filter_targets(commands)[0].positions == arm.positions


def test_default_mapper_keeps_sweep_while_live_configuration_opts_out(scene):
    from dexstation.inputs.master_mapping import LIVE_MAPPING_PARAMS, MappingParams, MasterPoseMapper
    default = MasterPoseMapper(scene, 'left')
    live = MasterPoseMapper(scene, 'left', LIVE_MAPPING_PARAMS)
    raw = np.degrees([.6, 0, 0, 0, 0, 0, 0]) - default.offset_deg
    assert MappingParams().sweep_enabled is True
    assert default.command(raw, None, np.zeros(7)).hold_reason == 'sweep'
    result = live.command(raw, None, np.zeros(7))
    assert result.reachable and result.hold_reason is None
    assert result.sweep_m is None and result.candidate_sweep_m is None
    assert result.sweep_method == 'disabled'


def test_live_full_exact_and_warm_solves_never_compute_a_path(rig, monkeypatch):
    mapper = rig.mappers['left']

    def forbidden(*args, **kwargs):
        raise AssertionError('The live path must not compute a sweep or executed path')

    for name in ('sweeps', 'sweep_bounds', 'executed_path', '_sweep_points'):
        monkeypatch.setattr(mapper, name, forbidden)
    raw = np.degrees([.6, 0, 0, 0, 0, 0, 0]) - mapper.offset_deg
    first = mapper.command(raw, None, np.zeros(7))
    assert first.reachable and first.certificate == 'full'
    exact = mapper.command(raw, first.q_deg, first.q_deg)
    assert exact.reachable and exact.certificate == 'exact'
    mapper._last_copy_deg = None
    warm = mapper.command(raw, exact.q_deg, exact.q_deg)
    assert warm.reachable and warm.certificate == 'warm'
    for result in (first, exact, warm):
        assert result.candidate_sweep_m is None and result.sweep_m is None
        assert result.candidate_cost_terms['sweep_m'] is None
    # The live gate's native boundary must not add a path check either.
    feed(rig, [.6, 0, 0, 0, 0, 0, 0])
    commands = rig.gate.filter()
    assert rig.gate.filter_targets(commands)


def test_live_unreachable_holds_without_computing_a_path(rig, monkeypatch):
    mapper = rig.mappers['left']
    mapper.lower[:] = -.001
    mapper.upper[:] = .001

    def forbidden(*args, **kwargs):
        raise AssertionError('Unreachable output must not trigger path calculations')

    monkeypatch.setattr(mapper, 'sweeps', forbidden)
    raw = np.degrees([.6, 0, 0, 0, 0, 0, 0]) - mapper.offset_deg
    result = mapper.command(raw, np.zeros(7), np.zeros(7))
    assert not result.reachable and result.hold_reason == 'unreachable'
    assert result.q_deg == (0.,)*7
    assert result.sweep_m is None and result.candidate_sweep_m is None


@pytest.mark.parametrize('kind', ['collision', 'angle'])
def test_target_collision_and_angle_checks_still_hold_with_details(rig, monkeypatch, kind):
    from dexstation.contracts.limits import AngularViolation, LimitReport, SpatialViolation
    seen = []

    def check(arms, hands):
        q = np.asarray(arms['left'])
        seen.append(q.copy())
        spatial, angular = [], []
        if q[0] > .4:
            if kind == 'collision':
                spatial = [SpatialViolation('left', 'arm', 'fixture_wall', -.001)]
            else:
                angular = [AngularViolation('left', 'J1', float(np.degrees(q[0])), 0., 'azimuth')]
        return LimitReport(not (spatial or angular), spatial, angular, {}, {})

    monkeypatch.setattr(rig.gate.limits, 'check', check)
    feed(rig, [.6, 0, 0, 0, 0, 0, 0])
    assert rig.gate.filter() == []
    row = rig.gate.decisions['left']
    assert row['state'] == 'hold' and row['reason'] == 'workspace_limit'
    details = row['limit_details']['workspace']
    assert details['spatial' if kind == 'collision' else 'angular']
    assert all(np.allclose(q, [.6, 0, 0, 0, 0, 0, 0]) or np.allclose(q, np.zeros(7)) for q in seen)
    assert any(np.allclose(q, [.6, 0, 0, 0, 0, 0, 0]) for q in seen)
    assert rig.gate.last['left'] == [0.]*7
    feed(rig, [.2, 0, 0, 0, 0, 0, 0], t=.01)
    assert rig.gate.filter()
    assert rig.gate.decisions['left']['state'] == 'following'


def test_target_model_angle_limit_holds_without_clipping(rig):
    from types import SimpleNamespace
    rig.backend.motion = SimpleNamespace(bounds=lambda channel: (np.full(7, -.4), np.full(7, .4)))
    feed(rig, [.6, 0, 0, 0, 0, 0, 0])
    assert rig.gate.filter() == []
    row = rig.gate.decisions['left']
    assert row['state'] == 'hold' and row['reason'] == 'arm_model_limit'
    assert row['limit_details']['model'][0]['joint'] == 'J1'
    assert rig.gate.last['left'] == [0.]*7


def test_recorded_decision_removes_alignment_and_sweep_telemetry(rig):
    import json
    feed(rig, [.6, 0, 0, 0, 0, 0, 0])
    commands = rig.gate.filter()
    rig.gate.filter_targets(commands)
    rig.gate.flush_events()
    decisions = [json.loads(line)['decision'] for line in rig.session.control_log.getvalue().splitlines()]
    removed = {'gaps_m', 'orientation_rad', 'command_gaps_m', 'thresholds', 'accepted_sweep_m'}
    assert decisions
    for row in decisions:
        assert not removed & row.keys()
        assert not {'candidate_sweep_m', 'sweep_limit_m'} & row.get('mapper', {}).keys()
        if 'mapper' in row:
            assert row['mapper']['sweep_enabled'] is False
    assert rig.intent.metadata()['pose_mapping']['parameters']['sweep_enabled'] is False
