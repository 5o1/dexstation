"""Runner CLI, generated-task validation, and saved-score profile selection."""
from dataclasses import asdict
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.contracts.versions import SDL3_LAYOUT_ID, SDL3_LAYOUT_V2_ID
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.generator import generate
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.profiles import load_profile
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.scorer import digest
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.tasks import validate_task, events_from_task

ROOT = Path(__file__).resolve().parents[1]
CANDIDATE = 'owner-same-group-frozen-candidate-v1'
HISTORICAL = ('owner-same-group-draft-v1', 'all-false-draft-v1')


@pytest.fixture
def runner():
    spec = importlib.util.spec_from_file_location('benchmark_run', ROOT/'scripts/tasks/xbox_gamepad_v3_4/benchmark_run.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('action', ['simulate', 'score'])
@pytest.mark.parametrize('names', [(), HISTORICAL, (CANDIDATE, *HISTORICAL)])
def test_cli_uses_only_requested_profiles_or_candidate_default(runner, monkeypatch, tmp_path, action, names):
    captured = []
    monkeypatch.setattr(runner, action, captured.append)
    argv = ['benchmark_run.py', action, '--output', str(tmp_path)]
    if action == 'simulate':
        for flag in ('--task', '--workbench', '--resources'):
            argv += [flag, str(tmp_path)]
        argv += ['--pre-roll-s', '1']
    else:
        argv += ['--public-legacy', str(tmp_path/'public.py')]
    for name in names:
        argv += ['--profile', name]
    monkeypatch.setattr(sys, 'argv', argv)
    runner.main()
    assert [p['id'] for p in captured[0].profiles] == list(names or (CANDIDATE,))


def test_compile_generated_task_with_explicit_profiles_and_exact_angles(runner, tmp_path):
    profile = load_profile(CANDIDATE)
    doc = generate(2026112000, profile=profile)
    path = tmp_path/'task.json'
    path.write_text(json.dumps(doc))
    compiled, events, angles, tasks, end = runner.compile_task(path, None, profiles=[profile])
    assert compiled == doc and end == doc['end_s']
    assert len(events) == 40 and len(tasks) == 5
    for task in doc['tasks']:
        for step in task['steps']:
            if 'direction_rad' in step:
                assert angles[step['id']] == step['direction_rad']
    # Validation must use every selected profile, not an implicit historical one.
    strict = load_profile(CANDIDATE)
    strict['O5']['value']['initial_idle_s'] = 3.
    with pytest.raises(ValueError, match='initial idle'):
        runner.compile_task(path, None, profiles=[profile, strict])


@pytest.mark.parametrize('end', [8192., math.nextafter(8192., math.inf), 20000.])
def test_task_rejects_scored_duration_at_or_beyond_binary64_horizon(end):
    profile = load_profile(CANDIDATE)
    doc = generate(2026112000, profile=profile)
    doc['end_s'] = end
    with pytest.raises(ValueError, match='8192'):
        validate_task(doc, profile)


def test_task_horizon_boundary_and_integer_clock_control():
    profile = load_profile(CANDIDATE)
    doc = generate(2026112000, profile=profile)
    doc['end_s'] = math.nextafter(8192., 0.)
    assert validate_task(doc, profile) is doc
    floor = profile['O11']['value']['floating_comparison_atol']
    assert floor == 1e-12
    assert math.ulp(doc['end_s']) < floor < math.ulp(8192.)
    errors = lambda start: [abs((tick+1)/1000 - tick/1000 - .001) for tick in range(start*1000, start*1000+20)]
    assert max(errors(100)) < floor < max(errors(8192))


@pytest.mark.parametrize('legacy', [False, True])
def test_score_uses_selected_profiles_and_records_digests(runner, monkeypatch, tmp_path, legacy):
    profiles = [load_profile(CANDIDATE), load_profile(HISTORICAL[1])]
    doc = generate(2026112000, profile=profiles[0])
    events, angles, tasks = events_from_task(doc)
    end = doc['end_s']
    if legacy:
        doc = {'schema': 'legacy', 'tasks': []}
        tasks = []
        monkeypatch.setattr(runner, 'runpy', SimpleNamespace(run_path=lambda _: {'score_step': lambda *a: {}}))
    for name, value in {
        'execution.json': {}, 'adapter.json': {'available': [True]*32, 'task_mask': [True]*32},
        'schedule.json': dict(events=[asdict(e) for e in events], angles=angles, tasks=tasks, end_s=end, pre_roll_s=1.),
        'task.json': doc, 'provenance.json': {'head': 'test-head', 'profiles': [{'id': 'original-run', 'sha256': 'original'}],
                                             'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_ID}}},
        'physics-mechanics.json': {}, 'source-hashes.json': {}, 'physical-layout.json': {},
        'geometry.json': {'controls': {}, 'signal_axes': {}},
    }.items():
        (tmp_path/name).write_text(json.dumps(value))
    np.savez(tmp_path/'game-stream.npz', times=np.array([0., 1.]), values=np.zeros((2, 32)))
    public = tmp_path/'public.py'
    public.write_text('# unchanged public legacy scorer fixture\n')
    run = dict(condition=dict(kind='preview', lead_s=None, window_s=1.), wall_elapsed_s=1., realtime_factor=1., simulated_s=end, aborted=False)
    monkeypatch.setattr(runner, 'load_evidence', lambda _: (run, {}, {}, np.array([0.]), np.zeros((1, 32)), {'diagnostics': {}}))
    calls = []
    def score_spy(*args, **kwargs):
        assert kwargs['contract_id'] == SDL3_LAYOUT_ID
        calls.append(kwargs['profile'])
        return dict(evidence_status='complete', physical_diagnostics={}, artifacts=[])
    monkeypatch.setattr(runner, 'score_episode', score_spy)
    runner.score(SimpleNamespace(output=tmp_path, profiles=profiles, repeat=1, asset_manifest=None, public_legacy=public))
    assert calls == profiles
    assert {p.name for p in tmp_path.glob('*.score.json')} == {p['id']+'.score.json' for p in profiles}
    provenance = json.loads((tmp_path/'provenance.json').read_text())
    assert provenance['profiles'] == [{'id': 'original-run', 'sha256': 'original'}]
    assert provenance['scoring_profiles'] == [dict(id=p['id'], sha256=digest(p)) for p in profiles]
    if legacy:
        assert all(json.loads((tmp_path/(p['id']+'.score.json')).read_text())['legacy'] for p in profiles)
        assert json.loads((tmp_path/'legacy-scores.json').read_text())['layout_id'] == SDL3_LAYOUT_ID


def test_v2_run_is_rejected_before_loading_evidence(runner, monkeypatch, tmp_path):
    provenance = {'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_V2_ID}}}
    (tmp_path/'provenance.json').write_text(json.dumps(provenance))
    (tmp_path/'adapter.json').write_text('{}')
    monkeypatch.setattr(runner, 'load_evidence', lambda path: pytest.fail('loaded v2 evidence'))
    with pytest.raises(ValueError, match=SDL3_LAYOUT_V2_ID):
        runner.score(SimpleNamespace(output=tmp_path))
    assert json.loads((tmp_path/'provenance.json').read_text()) == provenance


def test_offline_geometry_outputs_carry_v2_run_layout(monkeypatch, tmp_path):
    spec = importlib.util.spec_from_file_location(
        'benchmark_run_offline', ROOT/'scripts/tasks/xbox_gamepad_v3_4/benchmark_run_offline.py',
    )
    offline = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(offline)
    for name, value in {
        'provenance.json': {'gamepad_signals': {'gamepad': {'layout_id': SDL3_LAYOUT_V2_ID}}},
        'execution.json': {'captured_samples': 1},
        'physical-layout.json': {'joints': [], 'bodies': ['left:root']},
    }.items():
        (tmp_path/name).write_text(json.dumps(value))
    utility = tmp_path/'geometry.py'
    utility.write_text('# geometry fixture\n')
    monkeypatch.setattr(offline, 'geometry_utility', lambda _: None)
    model = SimpleNamespace(ledger=lambda: [{'exempt': False}], shapes=[],
                            fk=SimpleNamespace(moving=[], root='root', frames=lambda _: {}),
                            distances=lambda _: np.array([[0.1]]))
    monkeypatch.setattr(offline, 'SelfGeometry', lambda *_: model)
    monkeypatch.setattr(offline.inspect, 'getfile', lambda _: offline.__file__)
    monkeypatch.setitem(sys.modules, 'scipy.spatial.transform', SimpleNamespace(Rotation=None))
    np.save(tmp_path/'qpos.npy', np.empty((1, 0)))
    np.save(tmp_path/'body_pose.npy', np.array([[[0., 0., 0., 1., 0., 0., 0.]]]))
    for action, extra, report in [
        ('prepare', [], 'self-pair-ledger.json'),
        ('compute', ['--side', 'left', '--stop', '1'], 'left-offline-0-1.json'),
    ]:
        monkeypatch.setattr(sys, 'argv', ['benchmark_run_offline.py', action, '--output', str(tmp_path),
                                         '--geometry-utility', str(utility), *extra])
        offline.main()
        assert json.loads((tmp_path/report).read_text())['layout_id'] == SDL3_LAYOUT_V2_ID

