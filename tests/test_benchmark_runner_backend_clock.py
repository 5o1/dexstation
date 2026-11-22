"""Exercise the unchanged backend clock with a fake, nonphysical scene."""
from collections import Counter
from types import SimpleNamespace

from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner import Episode,Schedule,run_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Condition,Event


def backend():
    b=CollectionSapienBackend.__new__(CollectionSapienBackend)
    b._ticks=0;b._requested_time=0.;b.motion=None;b.robots={}
    b.scene=SimpleNamespace(step=lambda:None)
    b._has_robot_contact=lambda:False
    return b


def test_runner_detects_backend_anomalies_without_compensating():
    raw=backend();counts=Counter();expected=[]
    for call in range(1,113868):
        prior=raw._ticks;raw.step(.001);executed=raw._ticks-prior;counts[executed]+=1
        if executed!=1:expected.append((call,executed,raw._ticks))
    observed=backend()
    observed.observe=lambda:None;observed.apply=lambda commands:None
    controller=SimpleNamespace(deliver=lambda *args,**kwargs:None,observe=lambda o:None,poll=lambda now:[])
    evidence=SimpleNamespace(begin=lambda *args:None,capture=lambda *args:None,finish=lambda result:None)
    episode=Episode(Schedule((Event('one','one','a','press',1.2,1.3),),112.867,1.),Condition('preview'))
    result=run_episode(episode,observed,controller,evidence)
    assert not result['aborted']
    assert observed._ticks==raw._ticks and observed._requested_time==raw._requested_time
    anomalies=result['clock_integrity']['anomalies']
    assert [(a['call_index'],a['executed_substeps'],a['executed_tick_count']) for a in anomalies]==expected


def test_clock_flags_do_not_abort_or_modify_backend_requests():
    plant=SimpleNamespace(_ticks=0,_requested_time=0.,calls=0,requests=[])
    def step(dt):
        plant.calls+=1;plant.requests.append(dt);plant._requested_time+=dt
        plant._ticks+=0 if plant.calls==2 else 2 if plant.calls==3 else 1
    plant.step=step;plant.observe=lambda:None;plant.apply=lambda commands:None
    controller=SimpleNamespace(deliver=lambda *args,**kwargs:None,observe=lambda o:None,poll=lambda now:[])
    evidence=SimpleNamespace(begin=lambda *args:None,capture=lambda *args:None,finish=lambda result:None)
    episode=Episode(Schedule((Event('one','one','a','press',1.2,1.3),),2.,1.),Condition('preview'))
    result=run_episode(episode,plant,controller,evidence)
    assert not result['aborted'] and plant.requests==[.001]*3000
    assert [(a['call_index'],a['executed_substeps']) for a in result['clock_integrity']['anomalies']]==[(2,0),(3,2)]
