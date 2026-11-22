"""Clock, causal information, and scheduled evidence invariants."""
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner import Episode, Schedule, run_episode
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Condition, Event
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import score_episode


class Plant:
    def __init__(self, abort=None):
        self.tick,self.abort=0,abort
        self.commands=[]

    def observe(self):return self.tick
    def apply(self, commands):self.commands.append((self.tick,commands))
    def step(self, dt):
        self.tick+=1
        if self.tick==self.abort:raise FloatingPointError('test state failure')


class Controller:
    def __init__(self):self.cues=[];self.observed=[]
    def deliver(self, events, *, origin_s):self.cues.extend(events)
    def observe(self, obs):self.observed.append(obs)
    def poll(self, now):return tuple(e.id for e in self.cues)


class Evidence:
    def begin(self, schedule, count):self.schedule,self.planned,self.rows=schedule,count,[]
    def capture(self, tick, now):self.rows.append((tick,now))
    def finish(self, result):self.result=result


def event(id='first',start=.5):return Event(id,id,'a','press',start,start+.1)


def test_clock_and_preroll_do_not_wait_for_controller_readiness():
    schedule=Schedule((event(),),1.2,.1)
    class Late(Controller):
        def poll(self,now):
            self.ready=False
            self.restart_requested=True
            with pytest.raises(FrozenInstanceError):schedule.pre_roll_s=99
            return super().poll(now)
    evidence=Evidence();controller=Late();plant=Plant()
    result=run_episode(Episode(schedule,Condition('preview')),plant,controller,evidence)
    assert result['origin_s']==.1 and result['last_tick']==1300
    assert controller.observed[0]==100
    assert len(evidence.rows)==1301==result['planned_samples']
    np.testing.assert_allclose(np.diff([r[1] for r in evidence.rows]),.001,rtol=0,atol=1e-15)


@pytest.mark.parametrize('condition',[Condition('preview',window_s=.2),Condition('no_preview',lead_s=.2)])
def test_hidden_suffix_cannot_change_visible_commands(condition):
    common=event()
    outputs=[]
    for suffix in [event('hidden-A',1.),event('hidden-B',1.1)]:
        plant=Plant();evidence=Evidence();controller=Controller()
        run_episode(Episode(Schedule((common,suffix),1.8,0),condition),plant,controller,evidence)
        outputs.append([(tick,cmd) for tick,cmd in plant.commands if tick<800])
        assert all(d['delivered_s']>=d['nominal_reveal_s'] for d in evidence.result['deliveries'])
    assert outputs[0]==outputs[1]


def test_preview_right_boundary_is_strict_and_groups_deliver_together():
    a=event();b=Event('other',a.group,'b','press',.5,.7)
    evidence=Evidence()
    run_episode(Episode(Schedule((a,b),1.,0),Condition('preview',window_s=.5)),Plant(),Controller(),evidence)
    assert [d['delivered_s'] for d in evidence.result['deliveries']]==[.017,.017]
    assert [d['delivered_lead_s'] for d in evidence.result['deliveries']]==[.483,.483]


def test_abort_retains_planned_ticks_and_all_scheduled_denominators():
    events=(event(),event('later',1.))
    evidence=Evidence()
    run=run_episode(Episode(Schedule(events,1.8,0),Condition('preview')),Plant(abort=200),Controller(),evidence)
    assert run['aborted'] and len(evidence.rows)==201 and evidence.planned==1801
    times=np.arange(201)*.001
    report=score_episode(events,times,np.zeros((201,32)),end_s=1.8,y_down=True,physics_rate_hz=1000,aborted=True)
    assert report['coverage']['scheduled_steps']==2
    assert report['event_counts']['fn']==4
    assert all(r['evidence']=='unobserved' for r in report['expected_events'])
    assert report['evidence_status']=='incomplete'
