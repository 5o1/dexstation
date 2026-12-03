"""Episode MP4 settings and the shared video reader."""

from fractions import Fraction
from pathlib import Path
import json
import re
import subprocess
import sys

FPS = 60
TIMESCALE = 60_000
CODEC = dict(encoder='hevc_nvenc', preset='p4', rate_control='constqp', qp=14,
             b_frames=0, gop=60, pixel_format='gbrp', color_space='rgb',
             color_range='pc', color_primaries='bt709', color_transfer='iec61966-2-1',
             profile='rext', fps=FPS, timescale=TIMESCALE)


def ffmpeg_tool(name):
    # Prefer the FFmpeg paired with the simulation Python (P0 used py312's
    # FFmpeg 8.1.1). The live encoder resolves its binary independently.
    bundled = Path(sys.executable).with_name(name)
    return str(bundled) if bundled.is_file() else name


def encode_command(path, width, height, fps=FPS):
    c = CODEC
    return [ffmpeg_tool('ffmpeg'), '-nostdin', '-hide_banner', '-loglevel', 'error',
            '-filter_threads', '2', '-f', 'rawvideo', '-pixel_format', 'rgb24',
            '-video_size', f'{width}x{height}', '-framerate', str(fps), '-i', 'pipe:0',
            '-c:v', c['encoder'], '-gpu', '0', '-preset', c['preset'], '-bf', str(c['b_frames']),
            '-g', str(c['gop']), '-delay', '0', '-rc-lookahead', '0', '-zerolatency', '1',
            '-pix_fmt', c['pixel_format'], '-colorspace', c['color_space'],
            '-color_range', c['color_range'], '-profile:v', c['profile'],
            '-color_primaries', c['color_primaries'], '-color_trc', c['color_transfer'],
            '-tune', 'ull', '-rc', c['rate_control'], '-qp', str(c['qp']),
            '-movflags', '+empty_moov+frag_keyframe+default_base_moof', '-flush_packets', '1',
            '-video_track_timescale', str(TIMESCALE), str(path)]


def video_path(episode, camera):
    name = camera['name']
    if not re.fullmatch(r'[a-z][a-z0-9_]*', name):
        raise ValueError(f'Invalid episode camera name: {name}')
    return Path(episode) / 'videos' / (name + '.mp4')


def frame_step(index, fps):
    return index * FPS // fps


def frame_count(rows, fps):
    return (rows * fps + FPS - 1) // FPS


def frame_mapping(fps):
    mapping = dict(first_frame=0, first_step=0)
    if FPS % fps == 0:
        return dict(mapping, step_stride=FPS // fps)
    return dict(mapping, control_hz=FPS, frame_hz=fps)


def video_fps(camera):
    return camera.get('codec', {}).get('fps', camera.get('recording_fps', FPS))


def read_video(episode, camera, *, rows=None):
    """Verify the frame timeline and return the video path and stream metadata."""
    path = video_path(episode, camera)
    if camera['file'] != path.relative_to(episode).as_posix() or not path.is_file():
        raise ValueError(f'Missing episode video: {camera["name"]}')
    count = camera['frame_count']
    fps = video_fps(camera)
    if type(fps) is not int or not 1 <= fps <= FPS or camera['mapping'] != frame_mapping(fps):
        raise ValueError('Invalid episode video frame-to-step mapping')
    if rows is not None and count != frame_count(len(rows), fps):
        raise ValueError('Episode camera frame count differs from control rows')
    if not path.resolve().is_relative_to(Path(episode).resolve()):
        raise ValueError('Episode video is outside its directory')
    stream, pts, warnings = probe_timeline(path)
    if len(pts) != count or aligned_video_prefix(stream, pts, fps) != count:
        raise ValueError(f'Invalid frame count or PTS for episode video {path}')
    return path, stream, warnings


def probe_timeline(path, *, recovering=False):
    decode_errors = ['-err_detect', 'explode'] if recovering else []
    command = [ffmpeg_tool('ffprobe'), '-v', 'error', *decode_errors, '-threads', '4', '-select_streams', 'v:0',
               '-show_frames', '-show_streams', '-show_entries',
               'frame=pts,pkt_pts:stream=codec_name,pix_fmt,width,height,r_frame_rate,time_base,has_b_frames',
               '-of', 'json', str(path)]
    try:
        result = subprocess.run(command, capture_output=True, check=not recovering, text=True)
        probe = json.loads(result.stdout)
        stream, = probe['streams']
        pts = [frame.get('pts', frame.get('pkt_pts')) for frame in probe.get('frames', [])]
        return stream, pts, result.stderr.strip()
    except (OSError, subprocess.CalledProcessError, KeyError, ValueError, ZeroDivisionError) as exc:
        raise ValueError(f'Could not decode episode video {path}: {exc}') from exc


def aligned_video_prefix(stream, pts, fps=FPS):
    try:
        pts_per_frame = 1 / (fps * Fraction(stream['time_base']))
    except (KeyError, ValueError, ZeroDivisionError) as exc:
        raise ValueError('Invalid episode video time base') from exc
    for step, value in enumerate(pts):
        expected = step * pts_per_frame
        tolerance = 0 if fps == FPS or expected.denominator == 1 else 1
        if type(value) is not int or abs(value - expected) > tolerance:
            return step
    return len(pts)


def trim_video(source, target, count):
    """Copy the initial frames of a recording with no reordered packets."""
    command = [ffmpeg_tool('ffmpeg'), '-nostdin', '-v', 'error', '-copyts', '-i', str(source),
               '-map', '0:v:0', '-c:v', 'copy', '-frames:v', str(count),
               '-video_track_timescale', str(TIMESCALE), str(target)]
    try:
        subprocess.run(command, capture_output=True, check=True, text=True)
    except (OSError, subprocess.CalledProcessError) as exc:
        raise ValueError(f'Could not recover {source}: {getattr(exc, "stderr", None) or exc}') from exc


def decode_video(episode, camera):
    """Yield RGB24 frames in control-row order without buffering the whole episode."""
    path = video_path(episode, camera)
    width, height = camera['resolution']
    with subprocess.Popen([ffmpeg_tool('ffmpeg'), '-v', 'error', '-threads', '4',
                           '-filter_threads', '2', '-i', str(path), '-map', '0:v:0',
                           '-pix_fmt', 'rgb24', '-threads', '1', '-f', 'rawvideo', 'pipe:1'],
                          stdout=subprocess.PIPE) as proc:
        try:
            for step in range(camera['frame_count']):
                pixels = proc.stdout.read(width * height * 3)
                if len(pixels) != width * height * 3:
                    raise ValueError(f'Truncated episode video at step {step}: {path}')
                yield frame_step(step, video_fps(camera)), pixels
            if proc.stdout.read(1) or proc.wait():
                raise ValueError(f'Unexpected video data or decode failure: {path}')
        finally:
            if proc.poll() is None:
                proc.kill()
