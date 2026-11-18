"""Appearance references from task/workbench specs must resolve in a public checkout."""
import json

import pytest

from dexstation.model.appearance import appearance_path, load_appearance


def test_builtin_configs_reference_resolves_to_package(tmp_path):
    # The gamepad task and the bench declare this historical path; the file lives in the package.
    path = appearance_path('configs/appearance/station_v3_3_fixture.json', tmp_path)
    assert path.is_file()
    assert load_appearance(path)['color_space'] == 'linear_rgb'


def test_file_next_to_spec_wins(tmp_path):
    local = tmp_path / 'configs/appearance/station_v3_3_fixture.json'
    local.parent.mkdir(parents=True)
    local.write_text(json.dumps(dict(name='local', color_space='linear_rgb', materials=[])))
    assert appearance_path('configs/appearance/station_v3_3_fixture.json', tmp_path) == local


def test_relative_reference_needs_source_dir():
    with pytest.raises(ValueError, match='source directory'):
        appearance_path('configs/appearance/station_v3_3_fixture.json', None)
