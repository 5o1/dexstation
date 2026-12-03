"""Configuration and shader scope for simulated operator cameras."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

from dexstation.render import operator_view
from dexstation.render.camera_shaders import CameraRenderer

VIEW_CONFIG = Path(operator_view.__file__).with_name('data') / 'operator_view.yaml'


def test_main_view_loads_declared_site_defaults_and_overrides(tmp_path, monkeypatch):
    path = tmp_path / 'site.json'
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(path))
    path.write_text('{}')
    effective = operator_view.load_config(VIEW_CONFIG)['main_view_renderer']
    assert effective == dict(renderer='rt', samples_per_pixel=1, denoiser='optix', path_depth=8)

    from dexstation.config.site import reload_site
    path.write_text(json.dumps({'operator': {'main_view_renderer': {'renderer': 'raster', 'path_depth': 4}}}))
    reload_site()
    assert operator_view.load_config(VIEW_CONFIG)['main_view_renderer'] == dict(
        effective, renderer='raster', path_depth=4)


def test_site_schema_and_example_declare_the_main_view_only():
    from helpers import ROOT, load_schema

    setting = load_schema('site')['properties']['operator']['properties']['main_view_renderer']
    defaults = {key: value['default'] for key, value in setting['properties'].items()}
    example = json.loads((ROOT/'configs/site.example.json').read_text())
    assert example['operator']['main_view_renderer'] == defaults
    assert setting['properties']['renderer']['enum'] == ['raster', 'rt']
    assert setting['x-read-by'] == ['render.operator_view']


@pytest.mark.parametrize(('key', 'value'), [('renderer', 'auto'), ('samples_per_pixel', 0),
                                            ('denoiser', 'auto'), ('path_depth', False)])
def test_bad_main_view_setting_names_field(tmp_path, monkeypatch, key, value):
    path = tmp_path / 'site.json'
    path.write_text(json.dumps({'operator': {'main_view_renderer': {key: value}}}))
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(path))
    with pytest.raises(ValueError, match=rf'operator\.main_view_renderer\.{key}'):
        operator_view.load_config(VIEW_CONFIG)


@pytest.mark.parametrize('value', [0, 2, -1, 61, True, 1.5])
def test_operator_aux_minimum_is_read_from_the_site(tmp_path, monkeypatch, value):
    path = tmp_path / 'site.json'
    monkeypatch.setenv('DEXSTATION_SITE_CONFIG', str(path))
    path.write_text('{}')
    assert operator_view.load_config(VIEW_CONFIG)['aux_min_fps'] == 0
    path.write_text(json.dumps({'operator': {'aux_min_fps': value}}))
    from dexstation.config.site import reload_site
    if value in (0, 2):
        reload_site()
        assert operator_view.load_config(VIEW_CONFIG)['aux_min_fps'] == value
    else:
        with pytest.raises(ValueError, match=r'operator\.aux_min_fps'):
            reload_site()


@pytest.mark.parametrize('letters', [True, False])
def test_main_selects_rt_pack_or_stock_and_applies_sampling(monkeypatch, letters):
    from xbox_gamepad_physics import robotwin
    from xbox_gamepad_physics.robotwin import cap_letters

    calls = []
    stock = object()
    render = SimpleNamespace(set_ray_tracing_path_depth=lambda depth: calls.append(('depth', depth)),
        RenderCameraComponent=lambda w, h, shader: SimpleNamespace(
            shader=shader, set_fovy=lambda *a, **kw: None))
    monkeypatch.setitem(sys.modules, 'sapien', SimpleNamespace(render=render,
        _oidn_tricks=SimpleNamespace(oidn_dll=SimpleNamespace(oidnIsCUDADeviceSupported=lambda index: index == 0)),
        Device=lambda _: SimpleNamespace(is_cuda=lambda: True, cuda_id=0),
        Entity=lambda: SimpleNamespace(add_component=lambda _: None)))
    monkeypatch.setattr(robotwin, 'apply_review_rendering', lambda **kw: calls.append(('review', kw)))
    monkeypatch.setattr(cap_letters, 'shader_directory', lambda kind: '/shader/' + kind)
    monkeypatch.setattr(cap_letters, 'bind_cap_letters',
        lambda camera, gamepad, *, kind: calls.append(('letters', kind)))

    cfg = dict(main_view_renderer=dict(renderer='rt', samples_per_pixel=2, denoiser='oidn', path_depth=6),
               cap_letters=letters, collection=True)
    scene = SimpleNamespace(add_camera=lambda *a: stock, add_entity=lambda _: None)
    backend = SimpleNamespace(scene=scene, gamepad=object())
    kind = operator_view.configure_operator_rendering(cfg)
    assert kind == 'rt'
    assert calls == [('review', dict(samples_per_pixel=2, denoiser='oidn')), ('depth', 6)]
    camera = CameraRenderer(backend, cfg, kind=kind).add('main', 2, 2, 1., .01, 2.)
    if letters:
        assert camera.shader == '/shader/rt'
        assert calls[-1] == ('letters', 'rt')
    else:
        assert camera is stock  # Scene camera inherits the configured stock RT shader.


@pytest.mark.parametrize('failure', ['missing cap-letter RT shader pack', 'missing OIDN library'])
def test_worker_failure_keeps_the_renderer_cause(tmp_path, monkeypatch, failure):
    def fail(run):
        raise RuntimeError(failure)

    monkeypatch.setattr(operator_view, 'render', fail)
    monkeypatch.setattr(operator_view.signal, 'signal', lambda *_: None)
    monkeypatch.setattr(sys, 'argv', ['operator_view', 'render', '--run', str(tmp_path)])
    with pytest.raises(RuntimeError, match=failure):
        operator_view.main()
    view = operator_view.OperatorView.__new__(operator_view.OperatorView)
    view.run = tmp_path
    view.roles = ('render',)
    view.children = [SimpleNamespace(poll=lambda: 1, returncode=1)]
    with pytest.raises(RuntimeError, match=failure):
        view.wait_ready()
    with pytest.raises(RuntimeError, match=failure):
        view.publish({})
    assert failure in view.worker_error(closing=True)


def test_oidn_unavailable_fails_before_creating_scene(monkeypatch):
    monkeypatch.setitem(sys.modules, 'sapien', SimpleNamespace())
    with pytest.raises(RuntimeError, match='could not load.*OIDN'):
        operator_view.configure_operator_rendering(dict(main_view_renderer=dict(
            renderer='rt', samples_per_pixel=1, denoiser='oidn', path_depth=8)))


def test_oidn_names_unsupported_cuda_device():
    device = SimpleNamespace(is_cuda=lambda: True, cuda_id=0, name='example GPU')
    library = SimpleNamespace(oidnIsCUDADeviceSupported=lambda _: False)
    sapien = SimpleNamespace(Device=lambda _: device, _oidn_tricks=SimpleNamespace(oidn_dll=library))
    with pytest.raises(RuntimeError, match='OIDN.*selected CUDA device.*example GPU'):
        operator_view.require_oidn(sapien)
