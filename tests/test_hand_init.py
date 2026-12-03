import pytest

from dexstation.runtime.controller import CollectionController, CollectionOptions
from helpers import bench_directory


def test_simulation_opens_only_selected_hand_without_recording(tmp_path):
    pytest.importorskip('sapien')
    output = tmp_path / 'hand-init'
    options = CollectionOptions('sapien', 'replay', output, None, workbench=str(bench_directory()),
                                task='empty', rate_hz=20, motion_profile='station',
                                hand_init=('left_hand',), clock='lockstep')
    controller = CollectionController(options)
    controller.run()
    row = controller.last_row
    assert row['sim_time_s'] == pytest.approx(9.5)
    assert row['commands']['left_hand']['motor_positions'][5] == 255
    assert row['commands']['right_hand'] is None
    assert controller.session.writer is None
    assert not list(output.glob('episode-*'))
