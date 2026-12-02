"""Numeric LeRobot layer separation; optional local data-tools dependency."""
from dataclasses import asdict
import json

import numpy as np
import pytest

from dexstation.control.commands import ArmCommand, HandCommand
from dexstation.examples.ar5_g20.mapping import G20_JOINT_NAMES
from dexstation.recording.lerobot_export import export_episode
from helpers import writer_for, observations, append


@pytest.mark.parametrize('task',['empty','xbox_gamepad_v3_4'])
def test_lerobot_uses_workbench_actions_and_task_namespaces(tmp_path,task):
    pq=pytest.importorskip('pyarrow.parquet')
    writer=writer_for(tmp_path/'source',task)
    commands={}
    for side in ('left','right'):
        commands[side+'_arm']=asdict(ArmCommand(side,(.2,)*7,0.))
        commands[side+'_hand']=asdict(HandCommand(side,dict.fromkeys(G20_JOINT_NAMES,.1),0.,(127.,)*20))
    for obs in observations(task):append(writer,obs,commands=commands)
    writer.close()
    result=export_episode(writer.path,tmp_path/'dataset')
    assert result['rows']==2 and result['features']['action']==[54]
    table=pq.read_table(tmp_path/'dataset/data/chunk-000/file-000.parquet')
    assert table['observation.state'].to_pylist()==[[0.]*56]*2
    assert table['action'].to_pylist()==np.asarray([[.2]*14+[127.]*40]*2,np.float32).tolist()
    keys=[key for key in table.column_names if key.startswith('observation.task.')]
    if task=='empty':assert keys==[]
    else:
        assert set(keys)=={'observation.task.gamepad_signal','observation.task.gamepad_mask','observation.task.control_joint_positions'}
        assert table['observation.task.gamepad_signal'].to_pylist()[0]==(np.arange(32)/31).tolist()
        info=json.loads((tmp_path/'dataset/meta/info.json').read_text())
        assert info['features']['observation.task.control_joint_positions']['names']==['axis','button']
        collection=json.loads((tmp_path/'dataset/meta/collection.json').read_text())
        assert collection['gamepad_signals']['gamepad']['layout_id']=='sdl3-gamepad-core-v1'
    expected='Empty table' if task=='empty' else 'Xbox gamepad on fixture v3.4'
    assert pq.read_table(tmp_path/'dataset/meta/tasks.parquet')['__index_level_0__'].to_pylist()==[expected]


@pytest.mark.parametrize('bilateral', [False, True])
def test_export_trims_until_all_commands_are_known_and_carries_forward(tmp_path, bilateral):
    pq = pytest.importorskip('pyarrow.parquet')
    writer = writer_for(tmp_path/'source', 'xbox_gamepad_v3_4')
    writer.meta['fps'] = 30
    arm = {side: asdict(ArmCommand(side, (.2 if side == 'left' else .4,)*7, 0.))
           for side in ('left', 'right')}
    hand = {side: asdict(HandCommand(side, dict.fromkeys(G20_JOINT_NAMES, .1), 0., (127.,)*20))
            for side in ('left', 'right')}
    partial = dict(left_arm=arm['left'], left_hand=hand['left'], right_arm=None, right_hand=None)
    other = dict(right_arm=arm['right'], right_hand=hand['right']) if bilateral else {}
    for index, commands in enumerate(({}, partial, other, dict(left_arm=arm['left']))):
        obs = next(observations('xbox_gamepad_v3_4'))
        obs.robot.sim_time_s = (index + 1)/30
        append(writer, obs, commands=commands)
    writer.close()
    destination = tmp_path/'dataset'
    result = export_episode(writer.path, destination)
    collection = json.loads((destination/'meta/collection.json').read_text())
    assert collection['leading_rows_trimmed'] == (2 if bilateral else 4)
    assert collection['carried_forward_rows'] == (dict(left_arm=1, left_hand=2, right_arm=1, right_hand=1)
                                                   if bilateral else dict.fromkeys(partial, 0))
    table = pq.read_table(destination/'data/chunk-000/file-000.parquet')
    assert result['rows'] == table.num_rows == (2 if bilateral else 0)
    assert table['action'].to_pylist() == (np.asarray([[.2]*7 + [.4]*7 + [127.]*40]*2, np.float32).tolist()
                                          if bilateral else [])
    if bilateral:
        assert table['observation.sim_time_s'].to_pylist() == pytest.approx([.1, 4/30])
        assert table['timestamp'].to_pylist() == pytest.approx([0., 1/30])
