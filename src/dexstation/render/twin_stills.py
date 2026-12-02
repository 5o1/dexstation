"""Save completed twin frames after the renderer exits, and serve matching stills."""

from hashlib import sha256
import fcntl
import json
import logging
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

from dexstation.render.auxiliary_views import TABLE_VIEW
from dexstation.render.camera_shaders import cap_letters_enabled

LOG = logging.getLogger(__name__)


def still_identity(scene, camera, definition):
    value = dict(workbench=scene.identity['workbench']['sha256'],
                 task=scene.identity['task']['sha256'], camera=camera, definition=definition)
    text = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return sha256(text.encode()).hexdigest()


def still_identities(scene, cfg):
    cameras = {row['name']: row['sim'] or row.get('auxiliary')
               for row in scene.camera_catalog if row['sim'] or row.get('auxiliary')}
    cameras['table'] = dict(TABLE_VIEW, **{key: value for key, value in cfg.get('overview', {}).items()
                                           if key in TABLE_VIEW})
    cap_letters = cap_letters_enabled(cfg)
    return {name: dict(workbench=scene.identity['workbench']['name'], task=scene.task['id'],
                       camera=name, scene_hash=still_identity(scene, name, definition), cap_letters=cap_letters)
            for name, definition in cameras.items()}


def runtime_root(path):
    root = Path(path).expanduser().resolve()
    if any((parent / '.git').exists() for parent in (root, *root.parents)):
        raise ValueError('Twin stills directory must be outside a code checkout')
    return root


def still_path(root, identity):
    keys = [identity[key] for key in ('workbench', 'task', 'camera')]
    if not all(re.fullmatch(r'[a-z][a-z0-9_]*', key) for key in keys):
        raise ValueError('Invalid twin still scope')
    return Path(root).joinpath(*keys).with_suffix('.png')


def matching_sidecar(path, identity):
    try:
        data = json.loads(path.with_suffix('.json').read_text())
        if (path.is_file() and type(data.get('capture_wall_time_ns')) is int and
                isinstance(data.get('image_sha256'), str) and
                all(data.get(key) == value for key, value in identity.items())):
            return data
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    return None


def read_still(path, identity):
    sidecar = matching_sidecar(path, identity)
    if sidecar is not None:
        try:
            pixels = path.read_bytes()
        except OSError:
            return None
        if sha256(pixels).hexdigest() == sidecar.get('image_sha256'):
            return pixels
    return None


def _atomic_write(path, data):
    with NamedTemporaryFile(dir=path.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            stream.write(data)
            stream.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def save_still(root, identity, png, *, capture_wall_ns, session):
    path = still_path(runtime_root(root), identity)
    runtime_root(path.parent).mkdir(parents=True, exist_ok=True)
    with (path.parent / '.write.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            previous = json.loads(path.with_suffix('.json').read_text())
            if previous.get('capture_wall_time_ns', 0) >= capture_wall_ns:
                return
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        sidecar = dict(identity, capture_wall_time_ns=capture_wall_ns, source_session=session,
                       image_sha256=sha256(png).hexdigest())
        _atomic_write(path, png)
        _atomic_write(path.with_suffix('.json'), (json.dumps(sidecar, indent=2) + '\n').encode())


def aux_path(run, name):
    return run / f'twin-{name}-frame.mmap'


def open_aux_frames(run, cfg, *, create=False):
    from xbox_gamepad_physics.teleop.stream.ipc import Latest
    from dexstation.render.auxiliary_views import auxiliary_options, frame_capacity
    options = auxiliary_options(cfg)
    capacity = frame_capacity(options['width'] // 2, options['height'] // 3)
    names = cfg.get('twin_aux_frames', ())
    return {name: Latest(aux_path(run, name),
                         frame_capacity(cfg['width'], cfg['height']) if name == cfg['view'] else capacity, create)
            for name in names if create or aux_path(run, name).is_file()}


def save_rendered_stills(run, root, session):
    from io import BytesIO
    from PIL import Image
    from xbox_gamepad_physics.teleop.stream.ipc import Latest, unpack
    from dexstation.render.auxiliary_views import frame_capacity

    cfg = json.loads((run / 'config.json').read_text())
    identities = cfg['twin_still_identities']
    frames = open_aux_frames(run, cfg)
    primary = cfg['view']
    if primary not in cfg.get('twin_aux_frames', ()):
        frames[primary] = Latest(run/'frame.mmap', frame_capacity(cfg['width'], cfg['height']))
    for name, latest in frames.items():
        try:
            sample = latest.read()
            if sample is None:
                continue
            meta, rgb = unpack(sample[1])
            output = BytesIO()
            Image.frombytes('RGB', (meta['width'], meta['height']), rgb).save(output, format='PNG', compress_level=1)
            save_still(root, identities[name], output.getvalue(),
                       capture_wall_ns=meta['capture_wall_ns'], session=session)
        except Exception:
            LOG.exception('Could not save twin still for %s', name)
        finally:
            latest.close()


if __name__ == '__main__':
    import sys
    logging.basicConfig(level=logging.INFO)
    try:
        save_rendered_stills(Path(sys.argv[1]), sys.argv[2], sys.argv[3])
    except Exception:
        LOG.exception('Could not save twin stills')
