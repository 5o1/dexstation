"""Retain authored URDF metadata and apply declared passive-drive roles."""
from copy import deepcopy

from dexstation.model.physics import joint_model


def apply_joint_model(articulation, model):
    for joint in articulation.get_active_joints():
        record = model.get(joint.name, {})
        # Native per-joint velocity clamps interact unstably with mimic tendons.
        # Keep the declaration for readback; enforcement belongs to VEL-REP.
        if record.get('mimic') is not None:
            joint.set_drive_property(stiffness=0., damping=0., force_limit=0., mode='force')
    return articulation


class _Builder:
    def __init__(self, builder, model, finish):
        self._builder, self._model, self._finish = builder, model, finish

    def __getattr__(self, name):
        return getattr(self._builder, name)

    def build(self, *args, **kwargs):
        return self._finish(self._builder.build(*args, **kwargs), self._model)


class DeclaredUrdfLoader:
    """Preserve native load/parse APIs, including assets that build after parse."""
    def __init__(self, loader, records=None):
        object.__setattr__(self, '_loader', loader)
        object.__setattr__(self, '_records', records)

    def _model(self, path):
        model = joint_model(path)
        scale = float(getattr(self._loader, 'scale', 1.))
        for record in model.values():
            if record['type'] == 'prismatic' and record['velocity'] is not None:
                record['velocity'] *= scale
                record['source'] += f' (URDF loader length scale {scale})'
        return model

    def _finish(self, articulation, model):
        apply_joint_model(articulation, model)
        if self._records is not None:
            self._records[id(articulation)] = deepcopy(model)
        return articulation

    def __getattr__(self, name):
        return getattr(self._loader, name)

    def __setattr__(self, name, value):
        setattr(self._loader, name, value)

    def load(self, path, *args, **kwargs):
        model = self._model(path)
        return self._finish(self._loader.load(str(path), *args, **kwargs), model)

    def load_multiple(self, path, *args, **kwargs):
        model = self._model(path)
        return [self._finish(a, model) for a in self._loader.load_multiple(str(path), *args, **kwargs)]

    def parse(self, path, *args, **kwargs):
        model = self._model(path)
        builders, actors, cameras = self._loader.parse(str(path), *args, **kwargs)
        return [_Builder(b, model, self._finish) for b in builders], actors, cameras


class DeclaredUrdfScene:
    def __init__(self, scene, records):
        self._scene, self._records = scene, records

    def __getattr__(self, name):
        return getattr(self._scene, name)

    def create_urdf_loader(self):
        return DeclaredUrdfLoader(self._scene.create_urdf_loader(), self._records)
