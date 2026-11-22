"""Actual encoded pixels and cadence determine live stream rate and level."""
import pytest

from dexstation.render.operator_stream import OperatorStream


def encoder_options(width, height, fps=60, *, auxiliary=True, cfg=None):
    stream = OperatorStream.__new__(OperatorStream)
    stream.width, stream.height, stream.fps = width, height, fps
    stream.auxiliary, stream.cfg = auxiliary, cfg or {}
    args = stream.encoder_args()
    return {flag: args[args.index(flag) + 1]
            for flag in ('-b:v', '-maxrate', '-bufsize', '-level:v')}


@pytest.mark.parametrize('width,height,fps,auxiliary,bitrate,buffer,level', [
    (1280, 720, 60, False, '6M', '300k', '3.2'),
    (340, 190, 60, True, '420573', '21029', '2.1'),
    (340, 190, 30, True, '210286', '10514', '1.3'),
    (340, 190, 46, True, '322439', '16122', '2.1'),
    (960, 540, 60, True, '3375k', '168750', '3.2'),
    (680, 570, 60, True, '2523438', '126172', '3.1'),
    (1920, 1620, 60, True, '20250k', '1012500', '5.1'),
    (1920, 1080, 60, False, '13500k', '675k', '4.2'),
    # Macroblock padding and per-axis limits matter as well as pixel area.
    (1280, 720, 30, False, '3M', '150k', '3.1'),
    (4096, 16, 1, True, '7111', '356', '4'),
])
def test_rate_buffer_and_lowest_level(width, height, fps, auxiliary, bitrate, buffer, level):
    assert encoder_options(width, height, fps, auxiliary=auxiliary) == {
        '-b:v': bitrate, '-maxrate': bitrate, '-bufsize': buffer, '-level:v': level}


@pytest.mark.parametrize('auxiliary,section', [(True, 'auxiliary'), (False, 'collection_main')])
@pytest.mark.parametrize('bitrate,buffer,level', [
    ('1.5M', '75k', '2.1'), ('450k', '22500', '2.1'),
    ('16000000', '800k', '3.2'),
])
def test_site_bitrate_override_wins(auxiliary, section, bitrate, buffer, level):
    cfg = {section: {'bitrate': bitrate}}
    assert encoder_options(340, 190, auxiliary=auxiliary, cfg=cfg) == {
        '-b:v': bitrate, '-maxrate': bitrate, '-bufsize': buffer, '-level:v': level}


def test_atlas_capacity_does_not_change_actual_stream_rate():
    assert encoder_options(340, 190, cfg={'auxiliary': {'width': 3840, 'height': 3240}}) == {
        '-b:v': '420573', '-maxrate': '420573', '-bufsize': '21029', '-level:v': '2.1'}
