"""Legacy default source identity and opt-in clock behavior."""
import hashlib
import inspect
import json
import threading
from collections import deque
from dataclasses import asdict
from pathlib import Path
from types import ModuleType

import numpy as np

import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_source
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner.legacy_controller import ExternalTimeline
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event


def original_source():
    text=Path(autopilot_source.__file__).read_text()
    text=text.replace('scene=None, external_clock=None):','scene=None):')
    text=text.replace('        self._external_clock = external_clock\n','')
    text=text.replace('self.tasks = load_tasks(tasks_path) if external_clock is None else external_clock.doc','self.tasks = load_tasks(tasks_path)')
    text=text.replace('self.timeline = Timeline(self.tasks, loop) if external_clock is None else external_clock','self.timeline = Timeline(self.tasks, loop)')
    text=text.replace('        if self._external_clock is not None:\n            return\n','')
    return text


def test_default_source_is_byte_identical_after_removing_only_adapter_branches():
    assert hashlib.sha256(original_source().encode()).hexdigest()=='35b5ae4f9da58cb4ecadc226dd5ce8be15ffa67ad4ecda12b12b01f421e55240'
    assert inspect.signature(autopilot_source.IkAutopilotSource).parameters['external_clock'].default is None


def test_default_poll_commands_and_labels_match_original_bytes():
    reference=ModuleType('benchmark_original_legacy_source')
    reference.__file__=autopilot_source.__file__
    exec(compile(original_source(),reference.__file__,'exec'),reference.__dict__)
    streams=[]
    for module in (reference,autopilot_source):
        source=module.IkAutopilotSource.__new__(module.IkAutopilotSource)
        source._external_clock=None
        source.tasks=dict(name='default-path-control',gap_s=.5,tasks=[dict(id='one',duration=1.,steps=[
            dict(control='a',hand='right',finger='thumb',action='press',t=.2,duration=.2)])])
        source.timeline=module.Timeline(source.tasks,False)
        source.arm_state=dict(left='ready',right='ready');source.mode=dict(left=0,right=0)
        source.arm_target={side:np.zeros(7) for side in source.mode}
        source._first_mode=lambda side:0
        source._plan_mode=lambda *args:None
        source._wrist=lambda *args:None
        # Isolate the clock and emitted-command envelope from unchanged IK.
        source._hand=lambda side,t,steps:(module.HandCommand(side,{'test_joint':float(any(s.start<=t<s.end for s in steps))},t),
            ','.join(s.key for s in steps if s.start<=t<s.end))
        source.history=deque();source.corrections={};source._step_arm_states={}
        source.ik_times=deque();source._lock=threading.Lock();source.restart_requested=False
        rows=[]
        source._emit=lambda command,t,frame:rows.append(dict(command=asdict(command),t=t,frame=frame))
        for now in (0.,.25,.5,.7,.9,1.2,2.1):
            source.timeline.advance(now)
            source.poll(now)
        source.recording_started()
        source.poll(5.)
        assert source.timeline.origin==5.5
        streams.append(json.dumps(rows,sort_keys=True,separators=(',',':')).encode())
    assert streams[0]==streams[1]


def test_external_epoch_cannot_restart_or_wait_for_readiness():
    timeline=ExternalTimeline(origin_s=.5,end_s=10)
    source=autopilot_source.IkAutopilotSource.__new__(autopilot_source.IkAutopilotSource)
    source._external_clock=timeline
    source.timeline=timeline
    source.recording_started()
    source._start_timeline(999)
    with pytest.raises(AttributeError):timeline.origin=123
    with pytest.raises(RuntimeError):timeline.start(123)
    assert timeline.origin==.5
    assert timeline.steps()==[]  # No full catalog or next-task leak.
    e=Event('opaque','group','a','press',1.,1.2)
    timeline.deliver([e],origin_s=.5)
    assert timeline.steps()[0].start==1.5
    assert len(timeline.doc['tasks'][0]['steps'])==1
    assert timeline.advance(2.)==[]
