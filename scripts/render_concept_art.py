#!/usr/bin/env python3
"""Station-only concept-art generation; never run this on WSL.

Fixed top-down view in bench world meters: eye=(0.45, 0.6202, 3.2),
target=(0.45, 0.6202, 1.0), up=(1, 0, 0) (the robot's forward points up in
the image, so its left arm appears on the image's left, as the operator sees
it). Only the arm and hand links are rendered: every other render body (table,
frame, column, backdrop, fixture, gamepad, cameras) is hidden first, otherwise
they occlude the robot. Perspective vertical FOV=50 degrees, 1280x720,
near=.001 m, far=20 m. The SVG viewBox is cropped to the union of the four
part masks plus a 4 % margin.
Segmentation channel 1 supplies per-link entity IDs, independently of color.
Each union mask is binarized and traced along pixel edges (including holes),
then simplified with closed-ring Ramer-Douglas-Peucker tolerance=1.5 pixels.
No stepping, random camera fit, lighting threshold, or timestamps. Identical
scene/assets and SAPIEN/device rasterization yield identical SVG bytes.
The shipped SVG is a schematic PLACEHOLDER until this command replaces it.

Run on an authorized station rendering device in the existing SAPIEN env:
  PYTHONPATH=src python scripts/render_concept_art.py --output \
    src/dexstation/server/web/concept/bench.svg
Default task=empty uses the shipped bench's initial pose; --task may select
another shipped task (gamepad needs its separately prepared release assets).
"""
import argparse
import math
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

WIDTH, HEIGHT = 1280, 720
EYE = (.45, .6202, 3.2)
TARGET = (.45, .6202, 1.0)
UP = (1., 0., 0.)
TOLERANCE_PX = 1.5
PARTS = ('left_arm', 'right_arm', 'left_hand', 'right_hand')


def contours(mask):
    """Clockwise exposed pixel edges; right turns separate diagonal islands."""
    import numpy as np
    padded = np.pad(mask.astype(bool), 1)
    center = padded[1:-1, 1:-1]
    outgoing = {}
    for neighbors, start, end in (
        (padded[:-2, 1:-1], (0, 0), (1, 0)),
        (padded[1:-1, 2:], (1, 0), (1, 1)),
        (padded[2:, 1:-1], (1, 1), (0, 1)),
        (padded[1:-1, :-2], (0, 1), (0, 0)),
    ):
        for y, x in np.argwhere(center & ~neighbors):
            a, b = (int(x)+start[0], int(y)+start[1]), (int(x)+end[0], int(y)+end[1])
            outgoing.setdefault(a, set()).add(b)
    directions = {(1, 0): 0, (0, 1): 1, (-1, 0): 2, (0, -1): 3}
    turn_order = {1: 0, 0: 1, 3: 2, 2: 3}
    while outgoing:
        start = min(outgoing)
        previous, current = start, min(outgoing[start])
        ring = [start]
        outgoing[start].remove(current)
        if not outgoing[start]:
            del outgoing[start]
        while current != start:
            ring.append(current)
            heading = directions[(current[0]-previous[0], current[1]-previous[1])]
            choices = outgoing[current]
            following = min(choices, key=lambda b: turn_order[(directions[(b[0]-current[0], b[1]-current[1])]-heading) % 4])
            choices.remove(following)
            if not choices:
                del outgoing[current]
            previous, current = current, following
        yield ring


def simplify_open(points, tolerance):
    import numpy as np
    values = np.asarray(points, dtype=float)
    keep = {0, len(points)-1}
    pending = [(0, len(points)-1)]
    while pending:
        first, last = pending.pop()
        if last-first < 2:
            continue
        delta = values[last]-values[first]
        length2 = float(delta @ delta)
        middle = values[first+1:last]
        weights = np.clip((middle-values[first]) @ delta / length2, 0., 1.) if length2 else np.zeros(len(middle))
        distances = np.linalg.norm(middle-(values[first]+weights[:, None]*delta), axis=1)
        index = int(distances.argmax())
        if distances[index] > tolerance:
            split = first+1+index
            keep.add(split)
            pending.extend(((first, split), (split, last)))
    return [points[i] for i in sorted(keep)]


def mask_path(mask):
    paths = []
    for ring in contours(mask):
        # Split a closed loop at its farthest point for stable RDP endpoints.
        split = max(range(1, len(ring)), key=lambda i: (ring[i][0]-ring[0][0])**2+(ring[i][1]-ring[0][1])**2)
        reduced = simplify_open(ring[:split+1], TOLERANCE_PX)[:-1] + simplify_open(ring[split:]+[ring[0]], TOLERANCE_PX)[:-1]
        if len(reduced) < 3:
            reduced = ring  # Preserve small disconnected components and holes.
        paths.append('M'+'L'.join(f'{x},{y}' for x, y in reduced)+'Z')
    return ' '.join(paths)


def part_link_ids(backend):
    result = {}
    for side, robot in (('left', backend.robot), ('right', backend.right_robot)):
        if robot is None:
            raise ValueError('Concept art requires the bimanual bench')
        hand = getattr(backend.spec, side+'_hand')
        names = {link.get('name') for link in ET.parse(hand.urdf).getroot().findall('link')}
        if side == 'right':
            names = {'right_'+name for name in names}
        for kind in ('arm', 'hand'):
            result[side+'_'+kind] = [link.entity.per_scene_id for link in robot.get_links()
                if (link.name in names) == (kind == 'hand')]
            if not result[side+'_'+kind]:
                raise ValueError(f'No links for {side}_{kind}')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('src/dexstation/server/web/concept/bench.svg'))
    parser.add_argument('--task', default='empty')
    args = parser.parse_args(argv)
    import numpy as np
    from dexstation.config.site import configure_runtime
    from dexstation.profiles.compose import compose, load_task, load_workbench
    from dexstation.config.defaults import DEFAULT_WORKBENCH
    from dexstation.backends.sapien_render import SapienBackend
    from xbox_gamepad_physics.examples.scene import look_at

    configure_runtime()
    # Same scene construction as a collection session (resolves the shipped workbench name).
    from dexstation.runtime.controller import CollectionOptions, compose_options
    scene = compose_options(CollectionOptions('sapien', 'udp', Path(tempfile.gettempdir()), 1., task=args.task, seed=0))
    with tempfile.TemporaryDirectory(prefix='concept-art-') as directory:
        backend = SapienBackend(scene, render=True, work_dir=directory)
        try:
            # Constructor reset() supplies the composed initial pose. No step().
            ids = part_link_ids(backend)
            import sapien
            keep = {i for part_ids in ids.values() for i in part_ids}
            for entity in backend.scene.entities:
                body = entity.find_component_by_type(sapien.render.RenderBodyComponent)
                if body is not None and entity.per_scene_id not in keep:
                    body.visibility = 0.  # only the arms and hands are drawn
            camera = backend.scene.add_camera('concept_front', WIDTH, HEIGHT, math.radians(50), .001, 20.)
            camera.entity.set_pose(look_at(np.asarray(EYE), np.asarray(TARGET), np.asarray(UP)))
            backend.scene.update_render()
            camera.take_picture()
            entities = np.asarray(camera.get_picture('Segmentation'))[..., 1]
            paths = {}
            for part in PARTS:
                mask = np.isin(entities, ids[part])
                if not mask.any():
                    raise ValueError(f'{part} is invisible from the fixed front camera; output was not replaced')
                paths[part] = mask_path(mask)
            union = np.isin(entities, sorted(keep))
            rows, cols = np.nonzero(union)
            pad = round(.04 * max(np.ptp(rows), np.ptp(cols)))
            x0, y0 = max(0, cols.min()-pad), max(0, rows.min()-pad)
            x1, y1 = min(WIDTH, cols.max()+1+pad), min(HEIGHT, rows.max()+1+pad)
            svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0} {y0} {x1-x0} {y1-y0}">',
                '  <!-- Simulation-derived initial-pose masks of the AR5 and G20 links; render_concept_art.py, top-down camera, RDP 1.5 px. -->']
            for part in PARTS:
                svg.append(f'  <g id="{part}" fill="var(--muted, #9a978f)" fill-rule="evenodd"><path d="{paths[part]}"/></g>')
            svg.append('</svg>\n')
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text('\n'.join(svg), encoding='utf-8')
        finally:
            backend.close()
    print(args.output)


if __name__ == '__main__':
    main()
