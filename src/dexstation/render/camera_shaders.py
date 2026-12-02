"""Scene-local camera creation and Xbox cap-letter binding."""
from functools import cached_property

from dexstation.config.site import site_value


def cap_letters_enabled(cfg=None):
    if cfg is not None and 'cap_letters' in cfg:
        return cfg['cap_letters']
    return site_value('operator.cap_letters')


class CameraRenderer:
    def __init__(self, backend, cfg=None, *, kind='default'):
        self.backend = backend
        self.kind = kind
        self.cap_letters = cap_letters_enabled(cfg) and getattr(backend, 'gamepad', None) is not None

    @cached_property
    def pack(self):
        if self.cap_letters:
            from xbox_gamepad_physics.robotwin.cap_letters import shader_directory
            return shader_directory(self.kind)
        return None

    def add(self, name, width, height, fovy, near, far, *, mount=None, pose=None, shader_dir=None):
        scene = self.backend.scene
        shader_dir = shader_dir or self.pack
        if shader_dir is None:
            if mount is None:
                return scene.add_camera(name, width, height, fovy, near, far)
            return scene.add_mounted_camera(name, mount, pose, width, height, fovy, near, far)

        import sapien
        camera = sapien.render.RenderCameraComponent(width, height, str(shader_dir))
        camera.name = name
        camera.set_fovy(fovy, compute_x=True)
        camera.near, camera.far = near, far
        if mount is None:
            entity = sapien.Entity()
            entity.name = name
            entity.add_component(camera)
            scene.add_entity(entity)
        else:
            mount.add_component(camera)
            camera.local_pose = pose
        if self.cap_letters:
            from xbox_gamepad_physics.robotwin.cap_letters import bind_cap_letters
            bind_cap_letters(camera, self.backend.gamepad, kind=self.kind)
        return camera
