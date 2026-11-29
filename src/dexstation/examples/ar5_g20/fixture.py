"""Provenance for the two fixture revisions used by the in-place gamepad task."""

GAMEPAD_FIXTURE_TASK = 'xbox_gamepad_v3_4'
LEGACY_FIXTURE_VERSION = 'gamepad-fixture-v3.4.0@f2ab6edd9fa1d2ba7f732376a471113406854a22'
_FIXTURE_VERSIONS = {
    'gamepad_fixture_out_v3_4': LEGACY_FIXTURE_VERSION,
    'gamepad_fixture_out_v3_5': 'gamepad-fixture-v3.5.0@b19b3e961e53da15c737bf873a4be3f02406dd6b',
}


def fixture_version(task, objects):
    """Use the asset URI so historical profiles keep their own revision."""
    if task != GAMEPAD_FIXTURE_TASK:
        return None
    for obj in objects:
        if obj.name == 'v3_visual_base_aluminum':
            mesh = obj.geometry.get('mesh')
            for directory, version in _FIXTURE_VERSIONS.items():
                if mesh == f'workspace://assets/derived/{directory}/meshes/base_aluminum.stl':
                    return version
    return None
