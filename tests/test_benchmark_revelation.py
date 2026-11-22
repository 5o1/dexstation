import ast
import json
from pathlib import Path
import pytest
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event, Condition, Revelation
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.legacy import events_from_legacy

ROOT = Path(__file__).resolve().parents[1]
PLUGIN = ROOT / 'src/dexstation/task_plugins/xbox_gamepad_v3_4'


def event(i, t, end=None, group=None):
    return Event(str(i), str(group or i), 'a', 'hold', t, end or t+.2)


def test_r01_fixed_lead():
    r = Revelation([event(1,1),event(2,1.2)], Condition('no_preview',lead_s=.5))
    assert r.visible(.499)==()
    assert [e.id for e in r.visible(.5)]==['1']
    assert len(r.visible(.7))==2


def test_r02_strict_window():
    r = Revelation([event(1,1),event(2,1.999),event(3,2)], Condition('preview'))
    assert [e.id for e in r.visible(1)]==['1','2']
    assert len(r.visible(1+1/60))==3


def test_r03_retention_and_r04_group_closure():
    ev = [event('a',2,2.2,'g'),event('b',2,2.5,'g')]
    for c,t in [(Condition('preview'),1.01),(Condition('no_preview',lead_s=.5),1.5)]:
        r=Revelation(ev,c)
        assert r.visible(t)==tuple(ev)
        assert r.visible(4)==tuple(ev)
        assert r.visible(t)[1].end_s==2.5
    r=Revelation([event(1,1.5,3)],Condition('preview'))
    assert r.visible(1)[0].end_s==3
    assert r.visible(2)[0].start_s==1.5


def test_r05_hidden_suffix_isolation():
    prefix=[event(1,1)]
    a=Revelation(prefix+[event(2,3)],Condition('preview'))
    b=Revelation(prefix+[event(99,7)],Condition('preview'))
    assert [a.visible(n/60) for n in range(121)]==[b.visible(n/60) for n in range(121)]


def test_r06_non_tick_onset():
    r=Revelation([event(1,1.013)],Condition('no_preview',lead_s=.1))
    delivered=next(n/60 for n in range(61) if r.visible(n/60))
    assert delivered==55/60
    assert r.visible(delivered)[0].start_s==1.013


def test_legacy_every_step_and_cycles_matches_original_scheduler():
    # Execute the unchanged scheduler AST in isolation: importing its module
    # would load controller dependencies irrelevant to this pure-clock test.
    tasks_ast=ast.parse((PLUGIN/'autopilot_tasks.py').read_text())
    source_ast=ast.parse((PLUGIN/'autopilot_source.py').read_text())
    names={'Step','task_steps','direction_vector'}
    selected=[n for n in tasks_ast.body if isinstance(n,(ast.ClassDef,ast.FunctionDef)) and n.name in names]
    selected += [n for n in source_ast.body if isinstance(n,ast.ClassDef) and n.name=='Timeline']
    from dataclasses import dataclass
    import math
    directions={'right':(1,0),'up_right':(1,1),'up':(0,1),'up_left':(-1,1),'left':(-1,0),'down_left':(-1,-1),'down':(0,-1),'down_right':(1,-1)}
    namespace={'dataclass':dataclass,'math':math,'DIRECTIONS':directions}
    exec(compile(ast.Module(body=selected,type_ignores=[]),'<legacy scheduler>','exec'),namespace)
    doc=json.loads((PLUGIN/'data/autopilot/game_combos_v1.json').read_text())
    doc['benchmark_clock']={'origin_s':2.125,'cycles':2}
    converted=events_from_legacy(doc)
    timeline=namespace['Timeline'](doc,loop=True)
    timeline.start(2.125)
    expected=[]
    for _ in range(2*len(doc['tasks'])):
        expected.extend(namespace['task_steps'](doc,timeline.index,timeline.origin))
        timeline.advance(timeline.origin+doc['tasks'][timeline.index]['duration']+timeline.gap)
    assert len(converted)==len(expected)
    assert [(s.start_s,s.end_s,s.control) for s in converted]==[(s.start,s.end,s.control) for s in expected]


@pytest.mark.parametrize('condition', [lambda: Condition('preview',window_s=0),lambda: Condition('no_preview'),lambda: Condition('unknown')])
def test_invalid_conditions(condition):
    with pytest.raises(ValueError): condition()


def test_reconstructed_started_task_prefix_and_clock_consistency():
    from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.legacy import started_task_prefix,check_archived_step_times
    doc=dict(gap_s=.2,tasks=[dict(duration=1.,steps=[dict(t=.1,control='a',action='press',duration=.2)])])
    events,tasks,end=started_task_prefix(doc,origin_s=.5,capture_end_s=1.8,tail_s=.5)
    assert len(events)==len(tasks)==2
    assert events[1].end_s>1.8 and end>=events[1].end_s+.5
    records=[dict(step='0.0',start=e.start_s,end=e.end_s) for e in events]
    check=check_archived_step_times(records,events,tolerance_s=.001)
    assert check['passed'] and check['checked_steps']==2
    records[1]['start']+=.002
    check=check_archived_step_times(records,events,tolerance_s=.001)
    assert not check['passed'] and check['max_start_error_s']==pytest.approx(.002)
    # An incorrect archived label does not alter expected schedule times.
    assert events[1].start_s==.5+1.+.2+.1
