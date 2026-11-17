"""Behavioral regressions for mapper authority and reference anchoring."""
from dataclasses import replace

import numpy as np

from dexstation.control.commands import ArmCommand
from test_live_pose_control import scene, rig, feed


def test_measured_offset_does_not_change_commands_or_states(rig):
    def run(offset):
        # Recreate the gate so only the observed joint offset differs.
        from dexstation.control.takeover import ArmTakeover
        from dexstation.inputs.master_mapping import LIVE_MAPPING_PARAMS, MasterPoseMapper
        from dexstation.runtime.controller import LiveControlGate
        mappers = {s: MasterPoseMapper(rig.scene, s, LIVE_MAPPING_PARAMS) for s in ('left', 'right')}
        gate = LiveControlGate(rig.scene, rig.backend, rig.session, rig.gate.limits,
                              ArmTakeover(rig.gate.takeover.parameters),
                              mappers=mappers, clock=lambda: rig.clock[0])
        rig.gate, rig.mappers = gate, mappers
        output = []
        for t in (0., .51, .52, .54):
            rig.backend._observation.robot.arm_q[0] = np.array(gate.last['left']) + offset
            feed(rig, [.04, 0, 0, 0, 0, 0, 0], t=t)
            commands = gate.filter_targets(gate.filter())
            output.append(([tuple(c.positions) for c in commands if isinstance(c, ArmCommand)],
                           gate.decisions['left']['state'], gate.decisions['left']['reason']))
        return output

    baseline = run(np.zeros(7))
    offset = run(np.radians([2.4, 0, 0, -1.6, 0, 0, 0]))
    assert baseline == offset
    assert any(commands for commands, _, _ in baseline)


def test_rejected_wp12_result_cannot_emit_a_command(rig, monkeypatch):
    mapper = rig.mappers['left']
    original = mapper.command

    def reject(*args):
        result = original(*args)
        return replace(result, reachable=False, hold=True, q_deg=None,
                       hold_reason='unreachable')

    monkeypatch.setattr(mapper, 'command', reject)
    for t in (0., .51, .52):
        feed(rig, [.02, 0, 0, 0, 0, 0, 0], t=t)
        assert not any(isinstance(c, ArmCommand) for c in rig.gate.filter()), (
            'No arm command may bypass a rejected WP12 result')


def test_native_intermediates_cannot_replace_an_accepted_output(rig):
    feed(rig, [.04, 0, 0, 0, 0, 0, 0])
    certified = rig.gate.filter()[0]
    # The native motion model may produce another joint vector; only the
    # accepted WP12 output may reach the backend.
    intermediate = replace(certified, positions=(.001, 0, 0, 0, 0, 0, 0))
    output = rig.gate.filter_targets([intermediate])
    assert output[0].positions == certified.positions
    assert rig.gate.last['left'] == list(certified.positions)
    # A later configured target rejection holds that exact output.
    rig.gate.limits.reject_arm = True
    feed(rig, [.2, 0, 0, 0, 0, 0, 0], t=.01)
    assert rig.gate.filter() == []
    assert rig.gate.decisions['left']['reason'] == 'workspace_limit'
    held = rig.gate.filter_targets([replace(certified, positions=(1.,)*7)])
    assert held[0].positions == certified.positions


def test_first_reference_comes_from_the_target_backend_holds(rig, monkeypatch):
    from dexstation.runtime.controller import LiveControlGate
    rig.backend.applied_reference['left_arm'] = [.1, 0, 0, 0, 0, 0, 0]
    rig.backend._observation.robot.arm_q[0] = [.14, 0, 0, -.03, 0, 0, 0]
    gate = LiveControlGate(rig.scene, rig.backend, rig.session, rig.gate.limits,
                          rig.gate.takeover, mappers=rig.mappers, clock=lambda: rig.clock[0])
    rig.gate = gate
    seen = []
    original = rig.mappers['left'].command

    def observe(raw, previous, q_now):
        seen.append(q_now.copy())
        return original(raw, previous, q_now)

    monkeypatch.setattr(rig.mappers['left'], 'command', observe)
    feed(rig, [.1, 0, 0, 0, 0, 0, 0])
    assert rig.gate.filter()
    np.testing.assert_array_equal(seen[0], np.degrees([.1, 0, 0, 0, 0, 0, 0]))


def test_unreachable_residuals_and_joint_limit_details(rig, monkeypatch):
    mapper = rig.mappers['left']
    original = mapper.command
    active = [()]

    def reject(*args):
        result = original(*args)
        return replace(result, reachable=False, hold=True, q_deg=None,
                       hold_reason='unreachable', active_limits=active[0],
                       candidate_errors=dict(position_m=.03, orientation_rad=.1, elbow_m=.02))

    monkeypatch.setattr(mapper, 'command', reject)
    feed(rig, [0.]*7)
    assert rig.gate.filter() == []
    row = rig.gate.decisions['left']
    assert row['state'] == 'hold' and row['reason'] == 'unreachable'
    assert row['mapper']['candidate_errors']['position_m'] == .03
    active[0] = ('J4:lower',)
    assert rig.gate.filter() == []
    row = rig.gate.decisions['left']
    assert row['state'] == 'hold' and row['reason'] == 'limit'
    assert row['mapper']['hold_reason'] == 'unreachable'
    assert row['limit_details']['joints'] == [dict(joint='J4', bound='lower', margin_deg=3.,
                                                 boundary_deg=float(np.degrees(mapper.lower[3])))]


def test_long_nearly_straight_wp12_step_has_no_alignment_fields(rig):
    feed(rig, [.2, 0, 0, 0, 0, 0, 0])
    commands = rig.gate.filter()
    row = rig.gate.decisions['left']
    assert row['state'] == 'following' and row['release']
    assert not {'gaps_m', 'orientation_rad', 'command_gaps_m', 'thresholds', 'accepted_sweep_m'} & row.keys()
    assert row['mapper']['sweep_enabled'] is False
    assert commands[0].positions == tuple(np.radians(row['mapper']['output_q_deg']))
    assert rig.gate.filter_targets(commands)[0].positions == commands[0].positions
