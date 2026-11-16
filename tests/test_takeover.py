"""Pose-only protocol: no equality of master/robot joint angles is assumed."""
import json
from pathlib import Path

import pytest

from dexstation.contracts.takeover import ArmState
from dexstation.control.takeover import ArmTakeover, load_takeover

PARAMS = dict(match_position_m=.05, match_orientation_rad=.35, match_dwell_s=.2, deviation_budget_m=.1)
GAPS = dict(elbow=.01, wrist=.02, palm=.03)


def test_initial_waiting_both_sides_and_snapshot_roundtrip():
    original = ArmTakeover(PARAMS)
    assert {a['state'] for a in original.snapshot()['arms'].values()} == {'waiting'}
    original.update(1., 'left', GAPS, .1)
    restored = ArmTakeover(PARAMS)
    restored.restore(json.loads(json.dumps(original.snapshot())))
    assert restored.snapshot() == original.snapshot()
    assert 'STOP' not in ArmState.__members__
    with pytest.raises(ValueError, match='mismatch'):
        ArmTakeover(dict(PARAMS, match_position_m=.04)).restore(original.snapshot())


def test_aligned_capture_following_budget_hold_matching():
    take = ArmTakeover(PARAMS)
    def update(t, gaps=GAPS, **kw):
        return take.update(t, 'left', gaps, .1, **kw)
    assert update(0).state is ArmState.MATCHING
    assert update(.1).dwell_progress == pytest.approx(.5)
    assert update(.21).state is ArmState.CAPTURE
    assert update(.22).state is ArmState.CAPTURE
    assert update(.23, command_gaps_m=dict.fromkeys(GAPS,.01)).state is ArmState.FOLLOWING
    assert update(.24, dict(GAPS, elbow=.101)).reason == 'deviation_budget'
    assert update(.25).state is ArmState.MATCHING
    assert update(.46).state is ArmState.CAPTURE
    assert update(.47, limit_ok=False).state is ArmState.HOLD
    assert update(.48).state is ArmState.MATCHING


@pytest.mark.parametrize('key',['elbow','wrist','palm','orientation'])
def test_pose_space_match_decision_and_correct_gaps(key):
    take=ArmTakeover(dict(PARAMS,match_dwell_s=0.))
    gaps=dict(GAPS, **({key:.06} if key != 'orientation' else {}))
    orientation=.36 if key=='orientation' else .1
    decision=take.update(0.,'left',gaps,orientation)
    assert decision.state is ArmState.MATCHING and not decision.release
    assert decision.gaps_m==gaps and decision.orientation_rad==orientation
    assert take.update(1.,'left',GAPS,.1).state is ArmState.CAPTURE


def test_continuous_dwell_and_arms_independent():
    take=ArmTakeover(PARAMS)
    take.update(0,'left',GAPS,.1)
    take.update(.15,'left',dict(GAPS,palm=.06),.1)
    assert not take.update(.3,'left',GAPS,.1).release
    assert take.update(.51,'left',GAPS,.1).state is ArmState.CAPTURE
    assert take.snapshot()['arms']['right']['state']=='waiting'
    with pytest.raises(ValueError,match='monotonic'):
        take.update(.1,'left',GAPS,.1)


@pytest.mark.parametrize('state', list(ArmState))
def test_stale_or_missing_current_state_returns_waiting(state):
    take=ArmTakeover(PARAMS)
    snapshot=take.snapshot();snapshot['arms']['left']['state']=state.value;take.restore(snapshot)
    result=take.update(1,'left',None,None,False)
    assert result.state is ArmState.WAITING and not result.release
    assert take.snapshot()['arms']['right']['state']=='waiting'


@pytest.mark.parametrize('key',list(PARAMS))
def test_null_refuses_enablement(key):
    with pytest.raises(ValueError,match='null'):
        ArmTakeover(dict(PARAMS,**{key:None}))


def test_v1_error_names_replacement_keys(tmp_path):
    path=tmp_path/'takeover.json';path.write_text(json.dumps(dict(schema='dexhand-takeover-v1',match_tolerance_deg=10.)))
    with pytest.raises(ValueError,match='match_position_m.*match_orientation_rad.*match_dwell_s.*deviation_budget_m'):
        load_takeover(path)


def test_workbench_configuration_enables_takeover():
    path=Path(__file__).resolve().parents[1]/'src/dexstation/examples/ar5_g20/data/takeover.json'
    take=load_takeover(path)
    assert take.parameters['provisional'] is True
    assert {a['state'] for a in take.snapshot()['arms'].values()}=={'waiting'}


def test_sweep_rejects_following_but_far_start_is_matching():
    take=ArmTakeover(dict(PARAMS,match_dwell_s=0.))
    assert take.update(0,'left',dict.fromkeys(GAPS,.8),1.,sweep_ok=False).state is ArmState.MATCHING
    assert take.update(1,'left',GAPS,.1,sweep_ok=False).state is ArmState.CAPTURE
    assert take.update(2,'left',GAPS,.1,command_gaps_m=dict.fromkeys(GAPS,0.)).state is ArmState.FOLLOWING
    assert take.update(3,'left',GAPS,.1,sweep_ok=False).reason=='sweep'
