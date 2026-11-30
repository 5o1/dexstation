"""Apply workbench options at PhysX system creation and verify the loaded pad."""
from contextlib import contextmanager
from copy import copy
from threading import Lock


_scene_config_lock = Lock()


@contextmanager
def sapien_scene_config(sapien, options):
    """Apply the declared overrides for one scene and restore SAPIEN defaults."""
    with _scene_config_lock:
        if not options:
            yield
            return
        previous = copy(sapien.physx.get_scene_config())
        config = copy(previous)
        for name, value in options.items():
            setattr(config, name, value)
        sapien.physx.set_scene_config(config)
        try:
            yield
        finally:
            sapien.physx.set_scene_config(previous)


def validate_gamepad_scene(scene, gamepad):
    from xbox_gamepad_physics.robotwin import recommended_scene_config

    recommended = recommended_scene_config(scene.get_timestep(), profile=gamepad.profile)
    flags = gamepad.scene_flags
    actual = dict(
        enable_tgs=bool(scene.physx_system.get_config().enable_tgs),
        enable_external_forces_every_iteration=flags.enable_external_forces_every_iteration,
    )
    expected = {name: recommended[name] for name in actual}
    if actual != expected:
        raise ValueError(f'Gamepad {gamepad.asset_id} requires PhysX scene flags {expected}; created scene has {actual}')
