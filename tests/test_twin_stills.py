"""Exercise persisted frame packets without opening a renderer or station device."""

from hashlib import sha256
import json
from pathlib import Path

import pytest

from dexstation.render.twin_stills import open_aux_frames, read_still, save_rendered_stills, save_still, still_path


def scope(camera='camera_3', scene_hash='current'):
    return dict(workbench='bench', task='grasp', camera=camera, scene_hash=scene_hash)


@pytest.mark.parametrize('rt_main', [False, True])
def test_save_final_main_and_auxiliary_frames(tmp_path, rt_main):
    from PIL import Image
    from dexstation.render.auxiliary_views import frame_capacity
    from xbox_gamepad_physics.teleop.stream.ipc import Latest, packet

    run = tmp_path/'view'
    run.mkdir()
    root = tmp_path/'stills'
    names = ('camera_3', 'left', 'right')
    cfg = dict(view='camera_3', width=2, height=2, twin_aux_frames=['left', 'right'],
               twin_still_identities={name: scope(name) for name in names})
    if rt_main:
        cfg['twin_aux_frames'].append('camera_3')
    (run/'config.json').write_text(json.dumps(cfg))
    frames = open_aux_frames(run, cfg, create=True)
    main = Latest(run/'frame.mmap', frame_capacity(2, 2), True)
    samples = [(main, 99 if rt_main else 178), (frames['left'], 232)]
    if rt_main:
        samples.append((frames['camera_3'], 178))
    for latest, color in samples:
        for value, wall in ((25, 100), (color, 200)):
            latest.write(packet(dict(width=2, height=2, capture_wall_ns=wall), bytes([value])*12))
    for latest in (main, *frames.values()):
        latest.close()

    save_rendered_stills(run, root, 'source-session')
    for name, color in (('camera_3', 178), ('left', 232)):
        path = still_path(root, scope(name))
        with Image.open(path) as image:
            assert image.getpixel((0, 0)) == (color,)*3
        assert json.loads(path.with_suffix('.json').read_text()) == dict(
            scope(name), capture_wall_time_ns=200, source_session='source-session',
            image_sha256=sha256(path.read_bytes()).hexdigest())
    assert not still_path(root, scope('right')).exists()


def test_identity_scope_pairing_and_capture_order(tmp_path):
    identity = scope()
    path = still_path(tmp_path, identity)
    save_still(tmp_path, identity, b'new', capture_wall_ns=200, session='second')
    save_still(tmp_path, identity, b'old', capture_wall_ns=100, session='first')
    assert read_still(path, identity) == b'new'
    for field, value in dict(workbench='another_bench', task='another_task',
                             camera='left', scene_hash='old_calibration').items():
        assert read_still(path, dict(identity, **{field: value})) is None
    path.write_bytes(b'torn image and sidecar pair')
    assert read_still(path, identity) is None


def test_runtime_save_refuses_checkout_and_resolved_symlink(tmp_path):
    checkout = tmp_path/'checkout'
    checkout.mkdir()
    (checkout/'.git').write_text('gitdir: elsewhere\n')
    link = tmp_path/'link'
    link.symlink_to(checkout, target_is_directory=True)
    for root in (checkout/'stills', link/'stills'):
        with pytest.raises(ValueError, match='outside a code checkout'):
            save_still(root, scope(), b'data', capture_wall_ns=100, session='session')
    assert sorted(path.name for path in checkout.iterdir()) == ['.git']
