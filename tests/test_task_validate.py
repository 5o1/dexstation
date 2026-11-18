"""Static validation must never execute task code or discover runtime registries."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace as NS

import pytest

from dexstation.cli import task

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / 'examples/plugins/minimal_task/src/minimal_task'


@pytest.fixture
def profile(tmp_path):
    root = tmp_path / 'minimal_task'
    shutil.copytree(EXAMPLE, root)
    data = json.loads((root / 'task.json').read_text())
    return root, data


def write(profile):
    root, data = profile
    (root / 'task.json').write_text(json.dumps(data))
    return root


@pytest.mark.parametrize('name', ['empty', 'tabletop_cube_grasp', 'xbox_gamepad_v3_3'])
def test_builtins_validate(name):
    assert task.validate(name) == {'valid': True, 'errors': []}
    assert task.validate(task._BUILTINS / name / 'data') == {'valid': True, 'errors': []}


def test_example_validates():
    assert task.validate(EXAMPLE) == {'valid': True, 'errors': []}


@pytest.mark.parametrize('change,path', [
    (lambda d: d.pop('title'), '$'),
    (lambda d: d.update(version='bad'), '$.version'),
    (lambda d: d.update(schema='dexhand-task-v999'), '$.schema'),
    (lambda d: d.update(fixtures='missing.json'), '$.fixtures'),
    (lambda d: d.update(appearance='missing.json'), '$.appearance'),
    (lambda d: d['cells'][0].update(module='web/missing.mjs'), '$.cells[0].module'),
    (lambda d: d['cells'][0].update(css='web/missing.css'), '$.cells[0].css'),
    (lambda d: d['cells'][0].update(module='../outside.mjs'), '$.cells[0].module'),
    (lambda d: d.update(panes=[dict(id='hi', title='Hi', module='web/missing.mjs')]), '$.panes[0].module'),
    (lambda d: d.update(sources=[dict(id='test', module='minimal_task.missing')]), '$.sources[0].module'),
    (lambda d: d.update(sources=[dict(id='test', module='not-valid.module')]), '$.sources[0].module'),
    (lambda d: d.update(sources=[dict(id='test', module='another_package.module')]), '$.sources[0].module'),
    (lambda d: d.update(evaluation={'offline': 'minimal_task'}), '$.evaluation.offline'),
    (lambda d: d.update(actions={'hi':dict(plugin='missing', while_recording='allowed')}), '$.actions.hi.plugin'),
    (lambda d: d.update(sources=[dict(id='test', module='minimal_task', task_sets='none/*.json')]), '$.sources[0].task_sets'),
    (lambda d: d.update(observations=[dict(name='custom', kind='plugin', plugin='missing')]), '$.observations[0].plugin'),
    (lambda d: d.update(assets=['absent.stl']), '$.assets'),
    (lambda d: d.update(recording={}), '$.recording'),
])
def test_must_fail_declaration(profile, change, path):
    change(profile[1])
    result = task.validate(write(profile))
    assert not result['valid'], result
    assert any(e['path'] == path for e in result['errors']), result


def test_builtin_recording_identifier_must_match(profile):
    profile[1]['id'] = 'tabletop_cube_grasp'
    result = task.validate(write(profile))
    assert any(e['path'] == '$.recording.format' for e in result['errors'])


def test_api_version_must_match(profile):
    root = write(profile)
    (root / '__init__.py').write_text('API_VERSION = 2\n')
    result = task.validate(root)
    assert any(e['path'] == '$.hooks.API_VERSION' for e in result['errors'])


def test_invalid_python_and_missing_source_hook(profile):
    root, data = profile
    data['sources'] = [{'id': 'test', 'module': 'minimal_task.source'}]
    write(profile)
    source = root / 'source.py'
    source.write_text('def broken(:\n')
    assert 'invalid Python' in str(task.validate(root))
    source.write_text('def nested():\n    def make_source(context): pass\n')
    assert 'missing top-level hook make_source' in str(task.validate(root))


def test_declared_py_path_is_parsed(profile):
    root, data = profile
    data['evaluation'] = {'offline': 'score.py'}
    write(profile)
    (root / 'score.py').write_text('raise RuntimeError("never execute")\ndef evaluate(episode): pass\n')
    assert task.validate(root)['valid']
    (root / 'score.py').write_text('evaluate = (\n')
    assert not task.validate(root)['valid']


def test_all_declared_paths_stay_inside_task(profile, tmp_path):
    root, data = profile
    outside = tmp_path / 'outside.mjs'
    outside.write_text('export function mount() {}')
    (root / 'web/escape.mjs').symlink_to(outside)
    data['cells'][0]['module'] = 'web/escape.mjs'
    result = task.validate(write(profile))
    assert any(e['path'] == '$.cells[0].module' and 'inside' in e['message'] for e in result['errors'])
    data['cells'][0]['module'] = str(outside)
    assert not task.validate(write(profile))['valid']


def test_fixture_assets_and_schema_are_checked(profile):
    root, data = profile
    data['fixtures'] = 'fixtures.json'
    write(profile)
    fixture = root / 'fixtures.json'
    fixture.write_text('{}')
    assert not task.validate(root)['valid']
    fixture.write_text(json.dumps([dict(name='fixture', type='static', geometry={'mesh':'absent.stl'},
        initial_pose={'frame':'world', 'pose':[0,0,0,1,0,0,0]},
        collision={'robots':True, 'environment':False, 'objects':False})]))
    assert any(e['path'] == '$.fixtures[0].geometry.mesh' for e in task.validate(root)['errors'])


def test_task_set_schema_identifier_is_checked(profile):
    root, data = profile
    (root / 'source.py').write_text('def make_source(context): pass\n')
    data['sources'] = [{'id':'test', 'module':'minimal_task.source', 'task_sets':'sets/*.json'}]
    (root / 'sets').mkdir()
    (root / 'sets/tasks.json').write_text('{"schema":"dexhand-autopilot-tasks-v999"}')
    result = task.validate(write(profile))
    assert any(e['path'] == '$.sources[0].task_sets.schema' for e in result['errors'])


def test_static_check_never_imports_raising_plugin_or_registry(profile, monkeypatch):
    root = write(profile)
    (root / '__init__.py').write_text('raise RuntimeError("plugin was executed")\ndef cell_state(task): return {}\n')
    import builtins
    original = builtins.__import__
    def guarded(name, *args, **kwargs):
        if name.startswith(('minimal_task', 'dexstation.runtime', 'dexstation.backends', 'dexstation.inputs')):
            raise AssertionError(f'forbidden import: {name}')
        return original(name, *args, **kwargs)
    monkeypatch.setattr(builtins, '__import__', guarded)
    assert task.validate(root)['valid']
    profile[1]['actions'] = {'bad': {'plugin':'absent', 'while_recording':'allowed'}}
    assert not task.validate(write(profile))['valid']


def test_installed_id_uses_metadata_without_loading(profile, monkeypatch):
    root = write(profile)
    class Entry:
        name = 'minimal_task'
        value = 'minimal_task:entry'
        dist = NS(files=['minimal_task/task.json'], locate_file=lambda file: root.parent / file)
        def load(self):
            pytest.fail('entry point executed by validator')
    monkeypatch.setattr(task.metadata, 'entry_points', lambda **kw: [Entry()])
    assert task.validate('minimal_task')['valid']


def test_cli_json_text_and_exit_codes(profile, capsys):
    root = write(profile)
    assert task.main(['task', 'validate', str(root), '--json']) == 0
    assert json.loads(capsys.readouterr().out) == {'valid': True, 'errors': []}
    profile[1]['cells'][0]['module'] = 'missing.mjs'
    write(profile)
    assert task.main(['task', 'validate', str(root)]) == 1
    assert capsys.readouterr().out.strip() == '$.cells[0].module: declared file does not exist inside the task directory'
    assert task.main(['task', 'validate', str(root), '--json']) == 1
    assert json.loads(capsys.readouterr().out)['errors'][0]['path'] == '$.cells[0].module'
    assert task.main(['task', 'validate', 'no_such_task']) == 1


def test_malformed_json(profile):
    root = write(profile)
    (root / 'task.json').write_text('{')
    assert not task.validate(root)['valid']


def test_symlinked_profile_cannot_escape_task(profile, tmp_path):
    root = write(profile)
    outside = tmp_path / 'outside.json'
    (root / 'task.json').rename(outside)
    (root / 'task.json').symlink_to(outside)
    assert not task.validate(root)['valid']


def test_referenced_format_identifier_is_checked(profile):
    root, data = profile
    (root / 'source.py').write_text('def make_source(context): pass\n')
    data['sources'] = [{'id':'test', 'module':'minimal_task.source', 'task_sets':'tasks.json'}]
    (root / 'tasks.json').write_text('{"format":"unknown-v999"}')
    result = task.validate(write(profile))
    assert any(e['path'] == '$.sources[0].task_sets.format' for e in result['errors'])


def asset_profile(profile, reference):
    root, data = profile
    data['fixtures'] = [dict(name='fixture', type='static', geometry={'mesh':reference},
        initial_pose={'frame':'world', 'pose':[0,0,0,1,0,0,0]},
        collision={'robots':True, 'environment':False, 'objects':False})]
    return write(profile)


def test_workspace_omitted_present_and_missing(profile, tmp_path, capsys):
    root = asset_profile(profile, 'workspace://assets/mesh/fixture.stl')
    workspace = tmp_path / 'workspace'
    workspace.mkdir()
    assert task.validate(root)['valid']  # Syntax only; no configured workspace is read.
    missing = task.validate(root, workspace=workspace)
    assert missing == {'valid':False, 'errors':[{
        'path':'$.fixtures[0].geometry.mesh', 'message':'declared workspace asset does not exist'}]}
    assert task.main(['task', 'validate', str(root), '--workspace', str(workspace), '--json']) == 1
    assert json.loads(capsys.readouterr().out) == missing
    mesh = workspace / 'assets/mesh/fixture.stl'
    mesh.parent.mkdir(parents=True)
    mesh.write_text('inert asset fixture')
    assert task.validate(root, workspace=workspace)['valid']
    assert task.main(['task', 'validate', str(root), '--workspace', str(workspace), '--json']) == 0
    assert json.loads(capsys.readouterr().out)['valid']


@pytest.mark.parametrize('reference', [
    'workspace://other/mesh.stl', 'workspace://[broken/mesh.stl', 'workspace://assets/',
    'workspace://assets/../outside.stl', 'workspace://assets/./mesh.stl',
    'workspace://assets//mesh.stl', 'workspace://assets/mesh.stl?query=1',
    'workspace://assets/mesh.stl#fragment', 'workspace://assets/%2e%2e/outside.stl',
    'workspace://assets/bad\\mesh.stl', 'workspace://assets/mesh with spaces.stl',
])
def test_workspace_reference_must_be_well_formed_and_contained(profile, reference):
    result = task.validate(asset_profile(profile, reference))
    assert not result['valid']
    assert result['errors'][0]['path'] == '$.fixtures[0].geometry.mesh'


def test_workspace_symlink_escape_fails(profile, tmp_path):
    root = asset_profile(profile, 'workspace://assets/mesh.stl')
    workspace = tmp_path / 'workspace'
    (workspace / 'assets').mkdir(parents=True)
    outside = tmp_path / 'outside.stl'
    outside.write_text('inert outside asset')
    (workspace / 'assets/mesh.stl').symlink_to(outside)
    assert not task.validate(root, workspace=workspace)['valid']


def test_gamepad_workspace_missing_and_present(tmp_path):
    # Materialize only inert files named by the declarations, not real meshes.
    assert task.validate('xbox_gamepad_v3_3')['valid']
    assert not task.validate('xbox_gamepad_v3_3', workspace=tmp_path)['valid']
    fixtures = json.loads((task._BUILTINS / 'xbox_gamepad_v3_3/data/fixtures.json').read_text())
    for fixture in fixtures:
        mesh = fixture.get('geometry', {}).get('mesh', '')
        if mesh.startswith('workspace://assets/'):
            file = tmp_path / mesh.removeprefix('workspace://')
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text('inert asset fixture')
    assert task.validate('xbox_gamepad_v3_3', workspace=tmp_path)['valid']


def test_bundled_alias_table_is_read_without_execution(profile, tmp_path, monkeypatch):
    resolver = tmp_path / 'resolver.py'
    resolver.write_text("raise RuntimeError('resolver must not execute')\n_RESOURCE_PATHS = {'configs/demo/': 'examples/ar5_g20/appearance/'}\n")
    monkeypatch.setattr(task, '_RESOURCE_RESOLVER', resolver)
    profile[1]['appearance'] = 'configs/demo/station_v3_3_fixture.json'
    assert task.validate(write(profile))['valid']
    profile[1]['appearance'] = 'configs/unknown/station_v3_3_fixture.json'
    assert 'unknown bundled resource alias' in str(task.validate(write(profile)))
    profile[1]['appearance'] = 'configs/demo/missing.json'
    assert not task.validate(write(profile))['valid']
    profile[1]['appearance'] = 'configs/demo/../outside.json'
    assert not task.validate(write(profile))['valid']


def test_existing_appearance_alias_is_valid_outside_task_directory(profile):
    profile[1]['appearance'] = 'configs/appearance/station_v3_3_fixture.json'
    assert task.validate(write(profile))['valid']
