"""Operator-only cameras and a nonoverlapping atlas, shared by live/offline views.

Task cameras use object-local vectors. Calibrated workbench cameras use
their declared optical poses and intrinsics.
"""
import math


TILE_WIDTH, TILE_HEIGHT = 960, 540
# Legacy standalone snapshots can still request the virtual overview.
AUXILIARY_VIEWS = ('table',)
ATLAS_WIDTH, ATLAS_HEIGHT = TILE_WIDTH * 2, TILE_HEIGHT * 3
# Full-atlas capacity; actual frame dimensions follow the subscribed views.
FOVY = math.radians(50)
NEAR = .001


def camera_declarations(backend=None, cfg=None):
    payload = (cfg or {}).get('runtime_scene')
    runtime = getattr(backend, 'runtime_scene', None)
    task = payload['task'] if payload is not None else runtime.task if runtime is not None else {}
    return sorted(task.get('auxiliary_cameras', []), key=lambda c: c['atlas_slot'])


def available_views(backend=None, cfg=None):
    runtime = getattr(backend, 'runtime_scene', None)
    payload = (cfg or {}).get('runtime_scene')
    if payload is not None:
        calibrated = (*payload.get('cameras', ()), *payload['task'].get('cameras', ()))
        pairs = (pair['name'] for pair in calibrated if pair['sim'] is not None)
    else:
        pairs = (pair.name for pair in getattr(runtime, 'camera_pairs', getattr(runtime, 'cameras', ())) if pair.sim is not None) if runtime is not None else ()
    main = (cfg or {}).get('view', 'camera_3')
    declared = tuple(c['id'] for c in camera_declarations(backend, cfg))
    standalone = AUXILIARY_VIEWS if payload is None and runtime is None else ()
    return tuple(name for name in dict.fromkeys((*declared, *standalone, *pairs)) if name != main)


def selected_views(values, available=AUXILIARY_VIEWS):
    """Validate demand and retain the declaration's fixed atlas order."""
    if not isinstance(values, list) or any(v not in available for v in values):
        raise ValueError('expected a list of auxiliary camera names')
    return [name for name in available if name in values]


# World-fixed table view: straight down from above the table, image top toward
# the gamepad (+x), shifted toward the robot so the area behind the arms stays
# in frame. Values are the operator_view.yaml `overview` camera the user first
# approved; that config section stays the source when present.
TABLE_VIEW = dict(position=(0.55, 0.6202, 2.60), target=(0.55, 0.6202, 0.767), up=(1., 0., 0.))


def table_vectors(cfg=None):
    import numpy as np
    declaration = next((camera for camera in camera_declarations(cfg=cfg) if camera['id'] == 'table'), None)
    source = declaration or TABLE_VIEW
    source = {key: source[key] for key in TABLE_VIEW}
    source.update({k: v for k, v in ((cfg or {}).get('overview') or {}).items() if k in TABLE_VIEW})
    return tuple(np.asarray(source[k], dtype=float) for k in ('position', 'target', 'up'))


def camera_vectors(transform, camera):
    """Transform declarative object-local position, target and up vectors."""
    import numpy as np
    position, target, up = (camera[k] for k in ('position', 'target', 'up'))
    def world(point):
        return (transform @ np.r_[point, 1.])[:3]
    return world(position), world(target), transform[:3, :3] @ up


def auxiliary_options(cfg=None):
    values = dict(width=ATLAS_WIDTH, height=ATLAS_HEIGHT,
                  framing_margin=1.12, background_color='#3a4048', point_light_shadows=True)
    values.update((cfg or {}).get('auxiliary', {}))
    for key in ('width', 'height'):
        if type(values[key]) is not int:
            raise ValueError('auxiliary dimensions must be integers')
    if values['width'] < ATLAS_WIDTH or values['height'] < ATLAS_HEIGHT or values['width'] % 64 or values['height'] * 32 != values['width'] * 27:
        raise ValueError('auxiliary capacity requires an even 32:27 size >=1920x1620, with width divisible by 64')
    margin = values['framing_margin']
    if isinstance(margin, bool) or not isinstance(margin, (int, float)) or not math.isfinite(margin) or margin <= 1:
        raise ValueError('auxiliary framing_margin must be finite and greater than 1')
    color = values['background_color']
    if not isinstance(color, str) or len(color) != 7 or color[0] != '#' or any(c not in '0123456789abcdefABCDEF' for c in color[1:]):
        raise ValueError('auxiliary background_color must be #RRGGBB')
    if type(values['point_light_shadows']) is not bool:
        raise ValueError('auxiliary point_light_shadows must be true or false')
    return values


def set_point_light_shadows(scene, enabled):
    """Recreate the scene's point lights with or without shadow maps; directional lights are untouched.

    SAPIEN fixes a light's shadow pass when the light is created: disable_shadow() on an
    existing light changed neither pixels nor cost on the station (2026-12-03), while a
    recreated light matched a scene built without point shadows pixel for pixel.
    """
    import sapien
    lights = [component for entity in scene.entities for component in entity.components
              if isinstance(component, sapien.render.RenderPointLightComponent) and component.shadow != enabled]
    for light in lights:
        position, color = list(light.entity.pose.p), list(light.color)
        near, far, size = light.shadow_near, light.shadow_far, light.shadow_map_size
        scene.remove_entity(light.entity)
        scene.add_point_light(position, color, shadow=enabled, shadow_near=near, shadow_far=far, shadow_map_size=size)


def view_basis(position, target, up):
    """Match look_at: image right, image up, optical forward."""
    import numpy as np
    forward = np.asarray(target) - np.asarray(position)
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, up)
    right /= np.linalg.norm(right)
    return np.column_stack((right, np.cross(right, forward), forward))


def fit_camera(vertices, vectors, width, height, margin=1.12):
    """Exact tangent fit of every world-space vertex, with fixed direction/up.

    At depth z relative to the target, |x-cx| <= tan_x * (d+z).
    The two opposing support planes give the feasible interval for cx (and cy).
    Its first nonempty distance is the exact minimum; no sphere/AABB proxy.
    Target depth is the midpoint of the mesh's depth range. The transverse
    center bisects opposing tangent supports, maximizing clearance at d_min.
    """
    import numpy as np
    points = np.asarray(vertices, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not len(points) or not np.isfinite(points).all():
        raise ValueError('framing requires finite, nonempty mesh vertices (N,3)')
    basis = view_basis(*vectors)
    # Subtract a nearby origin to retain precision under world translations.
    origin = points[0]
    local = (points - origin) @ basis
    z0 = (local[:, 2].min() + local[:, 2].max()) / 2
    z = local[:, 2] - z0
    ty = math.tan(FOVY / 2)
    tangents = (ty * width / height, ty)
    center, distances = [], []
    for axis, tangent in enumerate(tangents):
        upper = np.max(local[:, axis] - tangent*z)
        lower = np.min(local[:, axis] + tangent*z)
        center.append((upper + lower) / 2)
        distances.append((upper - lower) / (2*tangent))
    d_min = float(max(*distances, NEAR - z.min()))
    target = origin + basis @ np.array([*center, z0])
    distance = d_min * margin
    position = target - basis[:, 2]*distance
    return (position, target, vectors[2]), dict(d_min=d_min, distance=distance,
        margin=margin, **projection_bounds(points, (position, target, vectors[2]), width, height))


def projection_bounds(vertices, vectors, width, height):
    """Continuous pixel-edge coordinates, before occlusion/rasterization."""
    import numpy as np
    local = (np.asarray(vertices) - vectors[0]) @ view_basis(*vectors)
    fy = height / (2*math.tan(FOVY/2))
    uv = local[:, :2] / local[:, 2:3] * (fy, -fy) + (width/2, height/2)
    low, high = uv.min(axis=0), uv.max(axis=0)
    return dict(margins_px=dict(left=float(low[0]), right=float(width-high[0]),
        top=float(low[1]), bottom=float(height-high[1])),
        min_depth=float(local[:, 2].min()), max_depth=float(local[:, 2].max()))


class ObjectRenderMesh:
    """Read the actual attached render meshes once; apply current link poses."""
    def __init__(self, task_object):
        import numpy as np
        from sapien.render import RenderBodyComponent
        self.parts = []
        for link in task_object.links():
            entity = getattr(link, 'entity', link)
            body = entity.find_component_by_type(RenderBodyComponent)
            if body is None:
                continue
            for shape in body.render_shapes:
                pose = shape.local_pose.to_transformation_matrix()
                for part in shape.parts:
                    points = np.asarray(part.vertices, dtype=float) * np.asarray(shape.scale)
                    self.parts.append((entity, points @ pose[:3, :3].T + pose[:3, 3]))
        if not self.parts:
            raise ValueError('auxiliary framing requires attached object render meshes')

    def world_vertices(self):
        import numpy as np
        parts = []
        for entity, points in self.parts:
            pose = entity.pose.to_transformation_matrix()
            parts.append(points @ pose[:3, :3].T + pose[:3, 3])
        return np.concatenate(parts)


def background_entity_ids(backend):
    """Environmental surfaces, excluding the arms, hands and working fixture."""
    return (backend.table.per_scene_id, *(f.per_scene_id for f in backend.fixtures
        if f.name.startswith(('station_floor', 'station_backdrop', 'station_table_frame'))
        or f.name.endswith('table_apron')))


def auxiliary_rgb(camera, cfg=None, background_ids=(), *, background=None):
    """Composite auxiliary background surfaces; never mutate the render scene.

    SAPIEN Segmentation channel 1 is entity ID; zero denotes no surface.
    Working fixtures, robots, task objects and overlays retain their rendered pixels.
    Auxiliary display and video share the composited frame.
    """
    import cv2
    import numpy as np
    from dexstation.cameras.image import color_to_rgb8
    rgb = color_to_rgb8(camera.get_picture('Color'))
    empty = np.isin(np.asarray(camera.get_picture('Segmentation'))[..., 1], (0, *background_ids))
    if background is None:
        color = auxiliary_options(cfg)['background_color']
        background = np.empty_like(rgb)
        background[:] = [int(color[i:i+2], 16) for i in (1, 3, 5)]
    # Boolean RGB assignment walks each selected pixel in NumPy. copyTo uses
    # the same entity mask with a contiguous byte mask and RGB source.
    cv2.copyTo(background, empty.view(np.uint8), rgb)
    return rgb


def _copy_writable(source, destination):
    """Copy a shader tree into the run's work directory as owner-writable files.

    Shader packs may come from a read-only resource root; copytree would carry
    the read-only modes over and the compositor patch below could not be written.
    """
    import os
    import shutil
    import stat
    shutil.copytree(source, destination, dirs_exist_ok=True, copy_function=shutil.copyfile)
    for root, dirs, files in os.walk(destination):
        for name in (*dirs, *files):
            path = os.path.join(root, name)
            os.chmod(path, os.stat(path).st_mode | stat.S_IWUSR | stat.S_IRUSR)
    os.chmod(destination, os.stat(destination).st_mode | stat.S_IWUSR | stat.S_IRUSR)


def auxiliary_shader(directory, background_ids, color, *, source=None):
    """Apply the same entity mask in the raster compositor before RGB8 output.

    Extend the selected raster pack, retaining its common includes and lighting.
    """
    from pathlib import Path
    import shutil
    directory = Path(directory)
    if source is None:
        import sapien
        source = Path(sapien.__file__).resolve().parent/'vulkan_shader'/'default'
    _copy_writable(source, directory/'default')
    # Default shader includes refer to ../common as well as local files.
    _copy_writable(source.parent/'common', directory/'common')
    shader = directory/'default'/'composite0.frag'
    text = shader.read_text()
    condition = ' || '.join(f'seg.y == {int(value)}u' for value in (0, *background_ids))
    rgb = ', '.join(str(int(color[i:i+2], 16)) + '.0' for i in (1, 3, 5))
    end = text.rindex('}')
    shader.write_text(text[:end] + f'\n  if ({condition}) {{\n'
        f'    outColor = vec4(vec3({rgb}) / 255.0, 1.0);\n  }}\n' + text[end:])
    return directory/'default'


class AuxiliaryFraming:
    """Shared live/snapshot framing in each output's actual aspect ratio."""
    def __init__(self, backend, cfg=None):
        self.backend = backend
        self.declarations = {c['id']: c for c in camera_declarations(backend, cfg)}
        self.margin = (cfg or {}).get('auxiliary', {}).get('framing_margin')
        self.table = table_vectors(cfg)
        self.meshes = {}

    def vectors(self, name, width, height):
        if name == 'table':
            return self.table
        from dexstation.model.spec import pose_to_matrix
        camera = self.declarations[name]
        if camera['object'] is None:
            import numpy as np
            return tuple(np.asarray(camera[key]) for key in ('position', 'target', 'up'))
        obj = self.backend.objects[camera['object']]
        # Use the same composed root pose as the original fixed-root camera
        # path. Mesh vertices still use each link's current rendered pose.
        transform = pose_to_matrix(obj.definition.initial_pose_world)
        vectors = camera_vectors(transform, camera)
        if not camera['fit_render_meshes']:
            return vectors
        if camera['object'] not in self.meshes:
            self.meshes[camera['object']] = ObjectRenderMesh(obj)
        mesh = self.meshes[camera['object']]
        margin = self.margin if self.margin is not None else camera['framing_margin']
        return fit_camera(mesh.world_vertices(), vectors, width, height, margin)[0]


def frame_capacity(width, height):
    return width * height * 3 + 65536


def auxiliary_frame_capacity(cfg, view_key='auxiliary_views'):
    options = auxiliary_options(cfg)
    views = cfg.get(view_key, AUXILIARY_VIEWS)
    rows = max(3, (len(views) + 1) // 2)
    return frame_capacity(options['width'], rows * (options['height'] // 3))


def scaled_camera_definition(definition, width, height):
    from dataclasses import replace
    intr = definition.intrinsics
    sx, sy = width / intr.width, height / intr.height
    return replace(definition, intrinsics=replace(intr, width=width, height=height,
        fx=intr.fx*sx, fy=intr.fy*sy, cx=intr.cx*sx, cy=intr.cy*sy))


def tile_size(cfg=None, requested=None):
    """Fit live demand inside the declared tile; round down to even pixels."""
    options = auxiliary_options(cfg)
    width, height = options['width']//2, options['height']//3
    if requested is None:
        return width, height
    scale = min(1, TILE_WIDTH/width, TILE_HEIGHT/height,
                requested[0]/width, requested[1]/height)
    return max(2, int(width*scale)//2*2), max(2, int(height*scale)//2*2)


def atlas_tiles(cfg=None, backend=None, names=None, sizes=None, *, available=None, native=None):
    available = available_views(backend, cfg) if available is None else available
    selected = selected_views(list(available) if names is None else names, available)
    dimensions = {name: tile_size(cfg, sizes.get(name, [TILE_WIDTH, TILE_HEIGHT]) if sizes is not None else None)
                  for name in selected}
    dimensions.update({name: native[name] for name in selected if native and name in native})
    return pack_tiles(dimensions)


def pack_tiles(dimensions):
    """Pack exact pixel sizes; encoded tiles must not undergo aspect rounding twice."""
    # Two maximum-width tiles per shelf retains the original uniform packing,
    # while smaller tiles can share a shelf in declaration order.
    limit = 2*max((size[0] for size in dimensions.values()), default=0)
    tiles = {}
    x = y = shelf_height = 0
    for name, (width, height) in dimensions.items():
        if x + width > limit:
            x = 0
            y += shelf_height
            shelf_height = 0
        tiles[name] = dict(x=x, y=y, width=width, height=height)
        x += width
        shelf_height = max(shelf_height, height)
    return tiles


class AuxiliaryCameras:
    """Lazy camera creation; disabled cameras never take a picture."""
    def __init__(self, backend, cfg=None):
        import numpy as np
        from dexstation.render.camera_shaders import CameraRenderer
        self.backend = backend
        self.cfg = cfg or {}
        self.renderer = CameraRenderer(backend, self.cfg)
        self.options = auxiliary_options(self.cfg)
        if not self.options['point_light_shadows']:
            # Each point light redraws six shadow faces per exposure (about half of an aux exposure).
            set_point_light_shadows(backend.scene, False)
        self.framing = AuxiliaryFraming(backend, cfg)
        self.background_ids = background_entity_ids(backend)
        self.background = np.empty((self.options['height']//3, self.options['width']//2, 3), dtype=np.uint8)
        color = self.options['background_color']
        self.background[:] = [int(color[i:i+2], 16) for i in (1, 3, 5)]
        self.gpu_background = self.cfg.get('collection')
        self.shader_dir = None
        self.cameras = {}
        self.camera_sizes = {}
        self.calibrated = {camera.name: camera for camera in getattr(getattr(backend, 'spec', None), 'cameras', ())}

    def prepare(self, names, sizes=None, *, available=None, native=None):
        from xbox_gamepad_physics.examples.scene import look_at
        available = available_views(self.backend, self.cfg) if available is None else available
        selected = selected_views(names, available)
        tiles = atlas_tiles(self.cfg, self.backend, selected, sizes, available=available, native=native)
        for name in selected:
            tile = tiles[name]
            size = (tile['width'], tile['height'])
            if name in self.cameras and self.camera_sizes[name] != size:
                camera = self.cameras.pop(name)
                definition = self.calibrated.get(name)
                if definition is not None and definition.parent != self.backend.spec.world_frame:
                    camera.entity.remove_component(camera)
                else:
                    self.backend.scene.remove_camera(camera)
            if name not in self.cameras:
                if self.gpu_background and self.shader_dir is None:
                    self.shader_dir = auxiliary_shader(self.backend._work_dir/'auxiliary-shader',
                        self.background_ids, self.options['background_color'], source=self.renderer.pack)
                if name in self.calibrated:
                    from dataclasses import replace
                    from dexstation.render.review import create_spec_camera
                    definition = scaled_camera_definition(self.calibrated[name], *size)
                    camera = create_spec_camera(self.backend, replace(definition, name='aux_' + name),
                                                renderer=self.renderer, shader_dir=self.shader_dir)
                else:
                    camera = self.renderer.add('aux_' + name, *size, FOVY, NEAR, 20., shader_dir=self.shader_dir)
                self.cameras[name] = camera
                self.camera_sizes[name] = size
                if sizes is not None and name not in self.calibrated:
                    from dexstation.model.spec import CameraSpec, IntrinsicsSpec
                    width, height = tile_size(self.cfg)
                    focal = height/(2*math.tan(FOVY/2))
                    definition = CameraSpec(name, '', '', 'world', (0,0,0,1,0,0,0),
                        IntrinsicsSpec(width, height, focal, focal, width/2, height/2, (), 'pinhole'), '', '')
                    intr = scaled_camera_definition(definition, *size).intrinsics
                    camera.set_perspective_parameters(NEAR, 20., intr.fx, intr.fy, intr.cx, intr.cy, 0.)
            camera = self.cameras[name]
            # Fit at the declared aspect, then scale K; even rounding must not
            # move a fitted camera or change the part of the scene it sees.
            if name not in self.calibrated:
                camera.entity.set_pose(look_at(*self.framing.vectors(name, *tile_size(self.cfg))))
        if selected:
            # Publish all camera creations/poses once before taking pictures.
            self.backend.scene.update_render()
        return tiles

    def capture(self, names, sizes=None, *, available=None, native=None, admit=None):
        import numpy as np
        tiles = self.prepare(names, sizes, available=available, native=native)
        if admit is not None and not admit():
            return None
        width = max((tile['x'] + tile['width'] for tile in tiles.values()), default=0)
        height = max((tile['y'] + tile['height'] for tile in tiles.values()), default=0)
        atlas = np.zeros((height, width, 3), dtype=np.uint8)
        for name in tiles:
            # Submit every exposure before the first synchronous readback so
            # the GPU can render the other views while the CPU downloads one.
            self.cameras[name].take_picture()
        for name, tile in tiles.items():
            camera = self.cameras[name]
            if self.gpu_background:
                from dexstation.cameras.image import color_to_rgb8
                rgb = color_to_rgb8(camera.get_picture('Color'))
            else:
                rgb = auxiliary_rgb(camera, self.cfg, self.background_ids,
                    background=self.background[:tile['height'], :tile['width']])
            atlas[tile['y']:tile['y'] + tile['height'], tile['x']:tile['x'] + tile['width']] = rgb
        return atlas
