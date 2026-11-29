"""The physical convention at retarget, live ingress and stateful replay."""
from dataclasses import asdict
import json
import socket
from types import SimpleNamespace

import pytest

from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.examples.ar5_g20.model import LEGACY_G20_HAND_MODEL, L25_G20_HAND_MODEL
from dexstation.control.commands import hand_command_from_packet
from dexstation.control.protocol import HandCommandPacket
from dexstation.inputs.replay import CollectionReplay, CollectionUdpSource, Ros2Source
from dexstation.inputs.retarget_runtime import AnatomicalRetargeter, motor_values
from dexstation.recording.episode import EpisodeWriter
from helpers import observation


def test_owned_encoder_and_filter_preserve_open_relative_bins():
    roll = G20_JOINT_NAMES.index('thumb_cmc_roll')
    qpos = [0.] * len(G20_JOINT_NAMES)
    qpos[roll] = .7
    left = motor_values(qpos, G20_JOINT_NAMES, 'left')
    assert left[5:10] == [128., 127., 127., 127., 127.]
    assert AnatomicalRetargeter.hand_motor_convention == 'physical'
    engine = AnatomicalRetargeter.__new__(AnatomicalRetargeter)
    engine.side = 'left'
    engine.config = {'output_filter': dict(time_constant_s=0., max_motor_units_per_s=1.)}
    engine.seq = SimpleNamespace(joint_names=G20_JOINT_NAMES)
    engine.previous = None
    engine.solve = lambda node: (node, None)
    zero = [0.] * len(qpos)
    assert engine.step(zero, .5)[0]['position'][5] == 255.
    assert engine.step(qpos, .5)[0]['position'][5] == 255.  # half a count from open
    assert engine.step(qpos, 1.)[0]['position'][5] == 253.


def wire_datagram(value, convention=None):
    message = dict(type='command', hand='left', format='motor', name=[], position=[value]*20,
                   velocity=[], effort=[], stamp=1.)
    if convention is not None:
        message['hand_motor_convention'] = convention
    return json.dumps(message).encode()


def test_udp_requires_declaration_and_accepts_interleaved_conventions():
    udp = CollectionUdpSource('127.0.0.1', 0, stale_after_s=.5)
    packets = [wire_datagram(17.), wire_datagram(17., 'physical'), wire_datagram(17., 'handcore_left5')]
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            for packet in packets:
                sender.sendto(packet, udp.source.bound_address)
        udp.poll(0.)
        missing, physical, legacy = udp.drain_events()
        assert 'declare hand_motor_convention' in missing['error']
        assert physical['converted_command']['motor_positions'][5] == 17.
        assert legacy['converted_command']['motor_positions'][5:10] == (238., 17., 17., 17., 17.)
        assert legacy['wire_raw'] == {'datagram_hex': packets[-1].hex()}
        canonical = json.loads(bytes.fromhex(legacy['raw']['datagram_hex']))
        assert canonical['hand_motor_convention'] == 'physical'
        assert canonical['position'][5] == 238.
    finally:
        udp.close()


def ros_source():
    callbacks = {}

    class Node:
        def create_subscription(self, kind, topic, callback, qos):
            callbacks[topic] = callback
        def destroy_node(self):
            pass

    return Ros2Source(None, node=Node(), joint_state_type=object), callbacks


def ros_message(count, convention):
    return SimpleNamespace(name=[], position=[count]*20, velocity=[], effort=[],
                           header=SimpleNamespace(frame_id=convention,
                                                  stamp=SimpleNamespace(sec=5, nanosec=0)))


def test_ros_requires_declaration_and_legacy_topic_keeps_wire_counts():
    ros, callbacks = ros_source()
    topic = '/cb_left_hand_control_cmd'
    try:
        callbacks[topic](ros_message(17.5, ''))
        callbacks[topic](ros_message(17.5, 'physical'))
        missing, physical = ros.drain_events()
        assert 'declare hand_motor_convention' in missing['error']
        assert physical['raw']['position'][5] == 17.5
        assert physical['converted_command']['motor_positions'][5] == 18.
        callbacks[topic+'_handcore_left5'](ros_message(17.5, ''))
        legacy, = ros.drain_events()
        assert legacy['wire_raw']['position'][5] == 17.5
        assert legacy['raw']['position'][5] == 237.
        assert legacy['converted_command']['motor_positions'][5:10] == (237., 18., 18., 18., 18.)
    finally:
        ros.close()


@pytest.mark.parametrize('transport', ['ros2', 'udp'])
def test_old_and_new_journals_replay_to_same_physical_commands(tmp_path, transport):
    ros, callbacks = ros_source()
    message = ros_message(18., 'physical')
    message.position[5] = 237.
    callbacks['/cb_left_hand_control_cmd'](message)
    physical, = ros.drain_events()
    ros.close()
    if transport == 'udp':
        raw = {'datagram_hex': wire_datagram(18.).hex()}
    else:
        raw = dict(name=[], position=[18.]*20, velocity=[], effort=[])
    # Old raw packets carry left slot 5 = 18. Save the physical command a v1
    # reader would have received, including the other channels' counts.
    expected = [18.] * 20
    expected[5] = 237.
    physical_raw = (dict(datagram_hex=json.dumps(dict(json.loads(wire_datagram(18., 'physical')),
        position=expected, stamp=5.)).encode().hex()) if transport == 'udp'
        else dict(raw, position=expected))
    legacy_q = asdict(hand_command_from_packet(
        HandCommandPacket('left', 'motor', [], expected, [], [], 5.), hand_model=LEGACY_G20_HAND_MODEL))
    for label, event_raw in (('old', raw), ('new', physical_raw), ('l25', physical_raw)):
        path = tmp_path/label
        writer = EpisodeWriter(path, dict(input_source={'kind': transport},
            hand_model=L25_G20_HAND_MODEL if label == 'l25' else LEGACY_G20_HAND_MODEL,
            motion_initial_state={'input_clock_origin_ns': 10},
            recording_start_sim_time_s=0.))
        event = dict(physical, raw=event_raw, scheduled_sim_time_s=0.,
                     converted_command=physical['converted_command'] if label == 'l25' else legacy_q)
        if transport == 'udp' and label == 'old':
            data = json.loads(bytes.fromhex(event_raw['datagram_hex']))
            event['raw'] = dict(datagram_hex=json.dumps(dict(data, stamp=5.)).encode().hex())
        writer.append_inputs([event])
        writer.append(observation(), dict.fromkeys(('left_hand', 'right_hand', 'left_arm', 'right_arm')))
        obs = observation()
        obs.sim_time_s += .1
        writer.append(obs, dict.fromkeys(('left_hand', 'right_hand', 'left_arm', 'right_arm')))
        writer.close()
        manifest_path = path/'episode.json'
        manifest = json.loads(manifest_path.read_text())
        if label == 'old':
            manifest.update(format='dexhand-episode-v1')
            manifest.pop('hand_motor_convention', None)
            manifest.pop('hand_model')
            manifest_path.write_text(json.dumps(manifest))
        else:
            assert manifest['format'] == 'dexhand-episode-v2'
            assert manifest['hand_motor_convention'] == 'physical'
        replay = CollectionReplay(path, stateful=True)
        command, = replay.poll(0.)
        assert list(command.motor_positions) == expected
        if label == 'old':
            assert replay.drain_events()[0]['wire_raw'] == event['raw']
            baseline = command
        elif label == 'new':
            assert command == baseline
        else:
            assert command.joint_positions['thumb_cmc_roll'] == baseline.joint_positions['thumb_cmc_roll']
            assert command.joint_positions['index_mcp_roll'] == -baseline.joint_positions['index_mcp_roll']
            assert command.joint_positions['thumb_ip'] != baseline.joint_positions['thumb_ip']
