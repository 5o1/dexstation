"""Strict saved-episode validation and non-destructive discard sidecars."""
import json
import os
import shutil
from tempfile import TemporaryDirectory
from pathlib import Path
import time

from dexstation.recording.episode import read_episode, _read_layers, _read_jsonl, _check_rows, _check_input_event, _store_json, _json
from dexstation.recording.video import CODEC, FPS, aligned_video_prefix, frame_count, frame_mapping, frame_step, video_fps, probe_timeline, trim_video, video_path
from dexstation.contracts.versions import VIDEO_EPISODE_FORMATS


def check_integrity(path):
    path = Path(path)
    result = dict(episode_id=episode_id(path), state='running', passed=False, checked_wall_time_ns=time.time_ns(), checks={}, errors=[])
    try:
        from dexstation.contracts.versions import LEGACY_REAL_RECORDING_FORMAT, REAL_RECORDING_FORMAT
        manifest = json.loads((path/'episode.json').read_text())
        if manifest.get('format') in (LEGACY_REAL_RECORDING_FORMAT, REAL_RECORDING_FORMAT):
            from dexstation.recording.real import check_real_integrity
            return check_real_integrity(path)
        if 'task_streams' in manifest:
            result['task_streams'] = manifest['task_streams']
        if manifest['status'] == 'failed' and manifest.get('recording_error'):
            raise ValueError(manifest['recording_error'])
        episode = read_episode(path)
        meta = dict(episode.workbench.meta, **episode.meta)
        rows, events = episode.workbench.rows, episode.inputs
        if episode.warnings:
            result['warnings'] = episode.warnings
        result['checks']['strict_readback'] = True
        result['checks']['layer_alignment'] = True
        if episode.camera_videos:
            result['checks']['camera_video_timeline'] = True
        result['rows'] = len(rows)
        if meta['status'] not in ('complete', 'partial') or not rows:
            raise ValueError(meta.get('recording_error') or 'episode is incomplete or empty')
        if meta['status'] == 'partial':
            result.update(partial=True, passed=True, input_messages=len(events),
                          duration_s=meta['recording_end_sim_time_s']-meta['recording_start_sim_time_s'])
            result['state'] = 'passed'
            return result
        seq = [e['sequence'] for e in events]
        if any(b != a+1 for a, b in zip(seq, seq[1:])):
            raise ValueError('input sequence has a gap')
        received = meta.get('received_input_messages')
        if received is None:
            raise ValueError('no independent receiver boundary count')
        if received != len(events):
            raise ValueError('command journal count differs from receiver count')
        if events and (seq[0] != meta['receive_start_sequence'] or seq[-1]+1 != meta['receive_end_sequence']):
            raise ValueError('input sequence differs from receiver boundaries')
        result['checks']['receiver_count_and_sequences'] = True
        fps = float(meta['fps'])
        start = float(meta['recording_start_sim_time_s'])
        end = float(meta['recording_end_sim_time_s'])
        dt = max(float(meta.get('physics_timestep_s', 0)), 1e-6)
        expected = len(rows)/fps
        if abs(end-start-expected) > dt+1e-6:
            raise ValueError('row count and recorded duration differ')
        if abs(rows[-1]['sim_time_s']-end) > 1e-6 or abs(rows[0]['sim_time_s']-start-1/fps) > dt+1e-6:
            raise ValueError('row time boundaries differ')
        if any(abs(b['sim_time_s']-a['sim_time_s']-1/fps)>dt+1e-6 for a,b in zip(rows,rows[1:])):
            raise ValueError('row clock has a gap')
        result['duration_s'] = end-start
        result['input_messages'] = len(events)
        result['checks']['row_duration'] = True
        result['passed'] = True
    except (OSError, ValueError, KeyError, TypeError, ZeroDivisionError) as exc:
        result['errors'].append(str(exc))
    result['state'] = 'passed' if result['passed'] else 'failed'
    return result


def discard_episode(path, note=''):
    path = Path(path)
    if not (path/'episode.json').is_file():
        raise ValueError('episode not found')
    marker = dict(discarded=True, wall_time_ns=time.time_ns(), note=str(note))
    (path/'discarded.json').write_text(json.dumps(marker, ensure_ascii=False, indent=2)+'\n')
    return marker



def episode_id(path):
    path=Path(path)
    return path.parent.name+'~'+path.name


def pending_integrity(path, phase='saving'):
    return dict(episode_id=episode_id(path),state='pending',phase=phase,passed=None,checks={},errors=[])


def store_integrity(path, result):
    path=Path(path)
    previous = path/'integrity.json'
    if previous.exists():
        recovery = json.loads(previous.read_text()).get('recovery')
        if recovery is not None:
            result = dict(result, recovery=recovery)
    temporary=path/'integrity.json.tmp'
    temporary.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    temporary.replace(path/'integrity.json')


def read_integrity(path):
    path=Path(path)
    file=path/'integrity.json'
    if not file.exists():return pending_integrity(path,'awaiting_check')
    result=json.loads(file.read_text())
    # Legacy sidecars remain readable; bind them to their actual directory.
    result.setdefault('episode_id',episode_id(path))
    result.setdefault('state','passed' if result.get('passed') is True else 'failed' if result.get('passed') is False else 'pending')
    return result


def check_and_store(path):
    """CPU worker entrypoint: never imports or constructs a simulator."""
    path=Path(path)
    running=dict(pending_integrity(path,'checking'),state='running')
    store_integrity(path,running)
    result=check_integrity(path)
    store_integrity(path,result)
    return result


def _recover_video_prefix(path, manifest, workbench, count):
    if manifest['format'] not in VIDEO_EPISODE_FORMATS:
        return count, []
    declared = {camera['name']: camera for camera in manifest['camera_videos']}
    if len(declared) != len(manifest['camera_videos']):
        raise ValueError('Duplicate episode camera declaration')
    expected = workbench.get('recording_cameras')
    settings = {camera['name']: camera for camera in workbench.get('recording_camera_settings', [])}
    names = list(expected) if expected is not None else sorted(
        declared.keys() | {file.stem for file in (path/'videos').glob('*.mp4')})
    if set(declared) - set(names):
        raise ValueError('Episode video set differs from active camera declarations')
    if names and manifest['fps'] != FPS:
        raise ValueError(f'Episode video recovery requires {FPS} Hz control rows')
    cameras = []
    for name in names:
        descriptor = declared.get(name, settings.get(name, dict(name=name)))
        source = video_path(path, descriptor)
        if not source.is_file() or not source.resolve().is_relative_to(path.resolve()):
            raise ValueError(f'No recoverable frames for episode camera {name}')
        stream, pts, _ = probe_timeline(source, recovering=True)
        fps = video_fps(descriptor)
        prefix = aligned_video_prefix(stream, pts, fps)
        if stream['has_b_frames'] and prefix != len(pts):
            raise ValueError(f'Cannot recover reordered frames for episode camera {name}')
        count = min(count, frame_step(prefix, fps))
        descriptor = {key: value for key, value in descriptor.items() if key != 'recording_fps'}
        cameras.append((dict(descriptor, file=source.relative_to(path).as_posix(),
                             codec=descriptor.get('codec', dict(CODEC, fps=fps)),
                             resolution=[stream['width'], stream['height']],
                             mapping=frame_mapping(fps)), len(pts),
                        stream['has_b_frames']))
    return count, cameras


def recover_episode(path):
    """Trim a closed or abandoned recording to its strictly readable common prefix."""
    path = Path(path).resolve()
    _, layers = _read_layers(path, prefix=True)
    # Preserve the stored identity. The reader adds compatibility defaults in memory.
    manifest = json.loads((path/'episode.json').read_text())
    count, last = 0, -1.
    for rows in zip(*(layer.rows for layer in layers)):
        candidates = [type(layer)(layer.format, [row]) for layer, row in zip(layers, rows)]
        try:
            _check_rows(candidates, start_step=count, last=last,
                        clock_only=manifest.get('task_recording', {}).get('mode') == 'replace')
        except (ValueError, KeyError, TypeError):
            break
        count += 1
        last = rows[0]['sim_time_s']
    workbench = layers[0].meta
    count, cameras = _recover_video_prefix(path, manifest, workbench, count)
    if not count:
        raise ValueError('Episode has no complete aligned frames to recover')
    recovery = dict(original_status=manifest['status'], original_rows=manifest['rows'],
                    recovered_rows=count, checked_wall_time_ns=time.time_ns(), journals={}, videos={})
    if manifest['status'] == 'partial':
        recovery.update({key: manifest['recovery'][key] for key in ('original_status', 'original_rows')})
    with TemporaryDirectory(prefix='.recover-', dir=path.parent) as temporary:
        stage = Path(temporary)/path.name
        shutil.copytree(path, stage, copy_function=os.link, symlinks=True)
        replacements = []

        def rewrite(relative, rows):
            source = path/relative
            content = ''.join(_json(row)+'\n' for row in rows).encode('utf-8')
            recovery['journals'][str(relative)] = dict(original_bytes=source.stat().st_size,
                recovered_bytes=len(content), retained_rows=len(rows))
            (stage/relative).unlink()
            (stage/relative).write_bytes(content)
            replacements.append(relative)

        for descriptor, layer in zip(manifest['layers'], layers):
            directory = Path(descriptor['path'])
            rewrite(directory/'steps.jsonl', layer.rows[:count])
            rewrite(directory/'events.jsonl', layer.events)
        commands = Path('workbench/commands.jsonl')
        inputs, previous = [], (-1, -1)
        for event in _read_jsonl(path/commands, prefix=True):
            try:
                previous = _check_input_event(event, *previous)
            except (ValueError, KeyError, TypeError):
                break
            inputs.append(event)
        rewrite(commands, inputs)
        workbench['input_messages'] = len(inputs)
        workbench.setdefault('recording_start_sim_time_s',
                             layers[0].rows[0]['sim_time_s']-1/float(manifest['fps']))
        workbench['recording_end_sim_time_s'] = layers[0].rows[count-1]['sim_time_s']
        _store_json(stage/'workbench/meta.json', workbench)
        replacements.append(Path('workbench/meta.json'))
        videos = []
        for camera, decoded, reordered in cameras:
            retained = frame_count(count, video_fps(camera))
            relative = Path(camera['file'])
            if reordered and retained != decoded:
                raise ValueError(f'Cannot trim reordered frames for episode camera {camera["name"]}')
            if not reordered:
                (stage/relative).unlink()
                trim_video(path/relative, stage/relative, retained)
                replacements.append(relative)
            recovery['videos'][camera['name']] = dict(decoded_frames=decoded, retained_frames=retained)
            videos.append(dict(camera, frame_count=retained))
        manifest.update(status='partial', rows=count, recovery=recovery, camera_videos=videos)
        _store_json(stage/'episode.json', manifest)
        episode = read_episode(stage)
        for relative in replacements:
            (stage/relative).replace(path/relative)
        (stage/'episode.json').replace(path/'episode.json')
        result = check_integrity(path)
        store_integrity(path, dict(result, recovery=recovery))
    episode.path = path
    episode.video_streams = {name: (path/episode.camera_videos[name]['file'], stream)
                             for name, (_, stream) in episode.video_streams.items()}
    return episode


def main(argv=None):
    """Recover an interrupted layered episode; the untouched original is kept beside it."""
    import argparse
    parser = argparse.ArgumentParser(description=main.__doc__)
    parser.add_argument('episode', type=Path)
    args = parser.parse_args(argv)
    path = args.episode.resolve()
    if not (path/'episode.json').is_file():
        parser.error(f'not a layered episode: {path}')
    backup = path.with_name(path.name+'.before-recover')
    if backup.exists():
        parser.error(f'backup already exists: {backup}')
    shutil.copytree(path, backup, symlinks=True)
    episode = recover_episode(path)
    print(json.dumps(dict(episode=str(path), original=str(backup), status=episode.meta['status'],
                          rows=episode.meta['rows'])))
    return 0
