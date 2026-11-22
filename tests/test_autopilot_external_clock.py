"""Legacy default source identity and opt-in clock behavior."""
import hashlib
import inspect
from pathlib import Path

import pytest

from dexstation.task_plugins.xbox_gamepad_v3_4 import autopilot_source
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner.legacy_controller import ExternalTimeline
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.revelation import Event


def test_default_source_is_byte_identical_after_removing_only_adapter_branches():
    text=Path(autopilot_source.__file__).read_text()
    text=text.replace('scene=None, external_clock=None):','scene=None):')
    text=text.replace('        self._external_clock = external_clock\n','')
    text=text.replace('self.tasks = load_tasks(tasks_path) if external_clock is None else external_clock.doc','self.tasks = load_tasks(tasks_path)')
    text=text.replace('self.timeline = Timeline(self.tasks, loop) if external_clock is None else external_clock','self.timeline = Timeline(self.tasks, loop)')
    text=text.replace('        if self._external_clock is not None:\n            return\n','')
    assert hashlib.sha256(text.encode()).hexdigest()=='35b5ae4f9da58cb4ecadc226dd5ce8be15ffa67ad4ecda12b12b01f421e55240'
    assert inspect.signature(autopilot_source.IkAutopilotSource).parameters['external_clock'].default is None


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
