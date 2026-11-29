"""Nullable real recording fields and camera inventory; no private dependency."""
import json

from dexstation.recording.real import RealEpisodeWriter, difference
from dexstation.control.teleop_status import TeleopMonitor
from types import SimpleNamespace as N


def test_real_recording_fields_images_and_unknowns(tmp_path):
    writer=RealEpisodeWriter(tmp_path/'episode',dict(recording_start_sim_time_s=0.))
    row=dict(sim_time_s=.02,wall_time_ns=100,command={'left_arm':[.1,.2]},
             measured={'left_arm':None},command_minus_measured={'left_arm':None})
    captures={name:lambda name=name:(b'png-'+name.encode(),dict(image_stamp={'sec':3},name=name)) for name in ('camera_3','camera_1')}
    writer.append(row,captures);writer.close()
    result=json.loads((writer.path/'workbench/steps.jsonl').read_text())
    assert result['measured']['left_arm'] is None and result['command_minus_measured']['left_arm'] is None
    assert result['command']==row['command'] and set(result['cameras'])==set(captures)
    for name,image in result['cameras'].items():
        assert (writer.path/image['path']).read_bytes()==b'png-'+name.encode()
        assert image['metadata']['name']==name
    manifest = json.loads((writer.path/'episode.json').read_text())
    assert manifest['format'] == 'dexstation-real-v2'
    assert manifest['hand_motor_convention'] == 'physical'


def test_command_minus_measured_preserves_partial_unknowns():
    assert difference(None,[1.,2.]) is None
    assert difference([1.,2.],None) is None
    assert difference([1.,2.],[.25,None])==[.75,None]


def test_unknown_real_measurements_do_not_become_tracking_zeros():
    monitor=TeleopMonitor()
    observation=N(arm_q=None,hand_q=None)
    result=monitor.update(observation,{'left_arm':{'positions':[1.]*7}}, {'left_arm':[1.]*7},{},1.)
    assert result['arms']=={} and result['hands']=={}


def test_real_integrity_detects_deleted_camera_image(tmp_path):
    from dexstation.recording.integrity import check_integrity
    writer=RealEpisodeWriter(tmp_path/'episode',dict(recording_start_sim_time_s=0.,received_input_messages=0))
    writer.append(dict(sim_time_s=.02, command={'left_arm':[1.]}, measured={'left_arm':None},command_minus_measured={'left_arm':None}),
                  {'camera_3':lambda:(b'png',{'image_stamp':{'sec':1}})})
    writer.close()
    assert check_integrity(writer.path)['passed']
    (writer.path/'images/camera_3/000000.png').unlink()
    assert check_integrity(writer.path)['passed'] is False
