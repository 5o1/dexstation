"""Clock, causal information, and scheduled evidence invariants."""
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID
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


def event(id='first',start=1.2):return Event(id,id,'a','press',start,start+.1)


def test_clock_and_preroll_do_not_wait_for_controller_readiness():
    schedule=Schedule((event(),),2.,1.)
    class Late(Controller):
        def poll(self,now):
            self.ready=False
            self.restart_requested=True
            with pytest.raises(FrozenInstanceError):schedule.pre_roll_s=99
            return super().poll(now)
    evidence=Evidence();controller=Late();plant=Plant()
    result=run_episode(Episode(schedule,Condition('preview')),plant,controller,evidence)
    assert result['origin_s']==1. and result['last_tick']==3000
    assert controller.observed[0]==1000
    assert len(evidence.rows)==3001==result['planned_samples']
    np.testing.assert_allclose(np.diff([r[1] for r in evidence.rows]),.001,rtol=0,atol=1e-15)


@pytest.mark.parametrize('condition',[Condition('preview',window_s=.2),Condition('no_preview',lead_s=.2)])
def test_hidden_suffix_cannot_change_visible_commands(condition):
    common=event()
    outputs=[]
    for suffix in [event('hidden-A',2.),event('hidden-B',2.1)]:
        plant=Plant();evidence=Evidence();controller=Controller()
        run_episode(Episode(Schedule((common,suffix),3.,1.),condition),plant,controller,evidence)
        outputs.append([(tick,cmd) for tick,cmd in plant.commands if tick<2800])
        assert all(d['delivered_s']>=d['nominal_reveal_s'] for d in evidence.result['deliveries'])
    assert outputs[0]==outputs[1]


def test_preview_right_boundary_is_strict_and_groups_deliver_together():
    a=event(start=1.);b=Event('other',a.group,'b','press',1.,1.2)
    evidence=Evidence()
    run_episode(Episode(Schedule((a,b),2.,1.),Condition('preview',window_s=1.)),Plant(),Controller(),evidence)
    assert [d['delivered_s'] for d in evidence.result['deliveries']]==[.017,.017]
    assert [d['delivered_lead_s'] for d in evidence.result['deliveries']]==[.983,.983]
    assert all(d['nominal_reveal_s']==1/60 for d in evidence.result['deliveries'])


def test_abort_retains_planned_ticks_and_all_scheduled_denominators():
    events=(event(),event('later',2.))
    evidence=Evidence()
    run=run_episode(Episode(Schedule(events,3.,1.),Condition('preview')),Plant(abort=1200),Controller(),evidence)
    assert run['aborted'] and len(evidence.rows)==1201 and evidence.planned==4001
    times=np.arange(201)*.001
    report=score_episode(events,times,np.zeros((201,32)),contract_id=SDL3_LAYOUT_ID,end_s=3.,y_down=True,physics_rate_hz=1000,aborted=True)
    assert report['coverage']['scheduled_steps']==2
    assert report['event_counts']['fn']==4
    assert all(r['evidence']=='unobserved' for r in report['expected_events'])
    assert report['evidence_status']=='incomplete'


@pytest.mark.parametrize('pre_roll,onset',[(.5,1.2),(1.,.7)])
def test_information_preroll_and_initial_onset_are_validated_before_execution(pre_roll,onset):
    plant=Plant()
    with pytest.raises(ValueError):
        run_episode(Episode(Schedule((event(start=onset),),2.,pre_roll),Condition('preview')),plant,Controller(),Evidence())
    assert plant.tick==0


def test_preview_uses_nominal_cue_grid_and_remaps_catalog_identifiers():
    e=event('catalog:task99:step3',1.2168)
    controller=Controller();evidence=Evidence()
    run_episode(Episode(Schedule((e,),2.,1.),Condition('preview')),Plant(),controller,evidence)
    delivery=evidence.result['deliveries'][0]
    assert delivery['delivered_s']==.234
    assert delivery['nominal_reveal_s']==14/60
    assert controller.cues[0].id=='q00000000'
    assert controller.cues[0].group=='g00000000'
    assert 'catalog' not in repr(controller.cues)
