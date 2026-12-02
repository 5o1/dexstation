"""Episode MP4 settings and the shared video reader."""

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


def encode_command(path, width, height):
    c = CODEC
    return [ffmpeg_tool('ffmpeg'), '-nostdin', '-hide_banner', '-loglevel', 'error',
            '-filter_threads', '2', '-f', 'rawvideo', '-pixel_format', 'rgb24',
            '-video_size', f'{width}x{height}', '-framerate', str(FPS), '-i', 'pipe:0',
            '-c:v', c['encoder'], '-gpu', '0', '-preset', c['preset'], '-bf', str(c['b_frames']),
            '-g', str(c['gop']), '-delay', '0', '-rc-lookahead', '0', '-zerolatency', '1',
            '-pix_fmt', c['pixel_format'], '-colorspace', c['color_space'],
            '-color_range', c['color_range'], '-profile:v', c['profile'],
            '-color_primaries', c['color_primaries'], '-color_trc', c['color_transfer'],
            '-tune', 'ull', '-rc', c['rate_control'], '-qp', str(c['qp']),
            '-video_track_timescale', str(TIMESCALE), str(path)]


def video_path(episode, camera):
    name = camera['name']
    if not re.fullmatch(r'[a-z][a-z0-9_]*', name):
        raise ValueError(f'Invalid episode camera name: {name}')
    return Path(episode) / 'videos' / (name + '.mp4')


def read_video(episode, camera, *, rows=None):
    """Verify the frame timeline and return the video path and stream metadata."""
    path = video_path(episode, camera)
    if camera['file'] != path.relative_to(episode).as_posix() or not path.is_file():
        raise ValueError(f'Missing episode video: {camera["name"]}')
    count = camera['frame_count']
    if camera['mapping'] != dict(first_frame=0, first_step=0, step_stride=1):
        raise ValueError('Invalid episode video frame-to-step mapping')
    if rows is not None and count != len(rows):
        raise ValueError('Episode camera frame count differs from control rows')
    if not path.resolve().is_relative_to(Path(episode).resolve()):
        raise ValueError('Episode video is outside its directory')
    command = [ffmpeg_tool('ffprobe'), '-v', 'error', '-threads', '4', '-select_streams', 'v:0',
               '-show_frames', '-show_streams', '-show_entries',
               'frame=pts,pkt_pts:stream=codec_name,pix_fmt,width,height,r_frame_rate,time_base,has_b_frames',
               '-of', 'json', str(path)]
    try:
        result = subprocess.run(command, capture_output=True, check=True, text=True)
        probe = json.loads(result.stdout)
        stream, = probe['streams']
        pts = [frame.get('pts', frame.get('pkt_pts')) for frame in probe.get('frames', [])]
    except (OSError, subprocess.CalledProcessError, KeyError, ValueError) as exc:
        raise ValueError(f'Could not decode episode video {path}: {exc}') from exc
    if result.stderr:
        raise ValueError(f'Could not decode episode video {path}: {result.stderr.strip()}')
    if (stream['r_frame_rate'] != f'{FPS}/1' or stream['time_base'] != f'1/{TIMESCALE}'
            or pts != list(range(0, count * TIMESCALE // FPS, TIMESCALE // FPS))):
        raise ValueError(f'Invalid frame count or PTS for episode video {path}')
    if [stream['width'], stream['height']] != camera['resolution']:
        raise ValueError(f'Invalid resolution for episode video {path}')
    if camera['codec']['encoder'] == CODEC['encoder'] and (
            stream['codec_name'], stream['pix_fmt'], stream['has_b_frames']) != ('hevc', 'gbrp', 0):
        raise ValueError(f'Invalid HEVC RGB 4:4:4 stream for episode video {path}')
    return path, stream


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
                yield step, pixels
            if proc.stdout.read(1) or proc.wait():
                raise ValueError(f'Unexpected video data or decode failure: {path}')
        finally:
            if proc.poll() is None:
                proc.kill()
