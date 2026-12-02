"""Apply workbench options at PhysX system creation and verify the loaded pad."""
from contextlib import contextmanager
from copy import copy
from threading import Lock

from dexstation.config.site import site_value


_scene_config_lock = Lock()

# The config object's overload cannot set the dispatcher count. Copy all of
# its fields into the keyword overload so workbench flags and defaults survive.
_scene_config_fields = (
    'gravity', 'bounce_threshold', 'enable_pcm', 'enable_tgs', 'enable_ccd',
    'enable_enhanced_determinism', 'enable_friction_every_iteration',
    'enable_external_forces_every_iteration',
)


@contextmanager
def sapien_scene_config(sapien, options, *, cpu_workers=None):
    """Apply the declared overrides for one scene and restore SAPIEN defaults."""
    with _scene_config_lock:
        if not options and cpu_workers is None:
            yield
            return
        previous = copy(sapien.physx.get_scene_config())
        config = copy(previous)
        for name, value in (options or {}).items():
            setattr(config, name, value)
        if cpu_workers is None:
            sapien.physx.set_scene_config(config)
        else:
            fields = {name: getattr(config, name) for name in _scene_config_fields}
            sapien.physx.set_scene_config(**fields, cpu_workers=cpu_workers)
        try:
            yield
        finally:
            sapien.physx.set_scene_config(previous)


def create_sapien_cpu_scene(sapien, options=None):
    """Construct a collection physics scene and return its dispatcher count."""
    workers = site_value('physics.cpu_workers')
    with sapien_scene_config(sapien, options, cpu_workers=workers):
        scene = sapien.Scene([sapien.physx.PhysxCpuSystem()])
    return scene, workers


def validate_gamepad_scene(scene, gamepad):
    from xbox_gamepad_physics.robotwin import recommended_scene_config

    recommended = recommended_scene_config(scene.get_timestep(), profile=gamepad.profile)
    flags = gamepad.scene_flags
    actual = dict(
        enable_tgs=flags.enable_tgs,
        enable_external_forces_every_iteration=flags.enable_external_forces_every_iteration,
    )
    expected = {name: recommended[name] for name in actual}
    if actual != expected:
        raise ValueError(f'Gamepad {gamepad.asset_id} requires PhysX scene flags {expected}; created scene has {actual}')
