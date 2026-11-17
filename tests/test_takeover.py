"""Live takeover displays mapping acceptance without alignment measurements."""
import json
from pathlib import Path
from types import SimpleNamespace as N

import pytest

from dexstation.contracts.takeover import ArmState
from dexstation.control.takeover import ArmTakeover, load_takeover

PARAMS = dict(schema='dexhand-takeover-v3', parts=['left_arm', 'right_arm'])


def test_initial_waiting_and_snapshot_roundtrip():
    original = ArmTakeover(PARAMS)
    assert {a['state'] for a in original.snapshot()['arms'].values()} == {'waiting'}
    original.update(1., 'left', N(reachable=True))
    restored = ArmTakeover(PARAMS)
    restored.restore(json.loads(json.dumps(original.snapshot())))
    assert restored.snapshot() == original.snapshot()
    with pytest.raises(ValueError, match='mismatch'):
        restored.restore(dict(original.snapshot(), version=-1))


def test_first_accepted_frame_follows_without_pose_or_time_thresholds():
    take = ArmTakeover(PARAMS)
    for t in (0., .001):
        decision = take.update(t, 'left', N(reachable=True))
        assert decision.state is ArmState.FOLLOWING and decision.release
    assert take.snapshot()['arms']['right']['state'] == 'waiting'


@pytest.mark.parametrize('reason', ['unreachable'])
def test_rejection_holds_and_next_acceptance_follows_immediately(reason):
    take = ArmTakeover(PARAMS)
    decision = take.update(0., 'left', N(reachable=False, hold_reason=reason))
    assert decision.state is ArmState.HOLD and not decision.release and decision.reason == reason
    assert take.update(.001, 'left', N(reachable=True)).state is ArmState.FOLLOWING


def test_validity_waits_without_monotonic_time_regression():
    take = ArmTakeover(PARAMS)
    assert take.update(1., 'left', None).state is ArmState.WAITING
    assert take.waiting(2., 'left', 'stale_input').reason == 'stale_input'
    with pytest.raises(ValueError, match='monotonic'):
        take.waiting(1., 'left')


@pytest.mark.parametrize('version', ['v1', 'v2'])
def test_older_files_require_explicit_replacement(tmp_path, version):
    path = tmp_path/'takeover.json'
    path.write_text(json.dumps(dict(schema='dexhand-takeover-'+version)))
    with pytest.raises(ValueError, match='explicitly replace.*v3.*no conversion'):
        load_takeover(path)


@pytest.mark.parametrize('key', ['match_position_m', 'match_orientation_rad', 'match_dwell_s', 'deviation_budget_m'])
def test_v3_refuses_thresholds(key):
    with pytest.raises(ValueError, match='no thresholds'):
        ArmTakeover(dict(PARAMS, **{key: .1}))


def test_workbench_profile_has_no_alignment_configuration():
    path = Path(__file__).resolve().parents[1]/'src/dexstation/examples/ar5_g20/data/takeover.json'
    assert load_takeover(path).parameters == PARAMS
