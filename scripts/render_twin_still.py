#!/usr/bin/env python3
"""Render camera_3 at the composed initial pose on an authorized station only.

Use the same SAPIEN environment and resources as render_concept_art.py.
No simulation stepping, browser capture or hardware inputs are used.
"""
import argparse
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--task', default='empty')
    args = parser.parse_args(argv)
    from PIL import Image
    from dexstation.config.site import configure_runtime
    from dexstation.runtime.controller import CollectionOptions, compose_options
    from dexstation.backends.sapien_render import SapienBackend
    from dexstation.render.review import create_spec_camera
    from dexstation.cameras.image import color_to_rgb8
    from dexstation.render.twin_stills import runtime_root

    runtime_root(args.output)

    configure_runtime()
    scene = compose_options(CollectionOptions('sapien', 'udp', Path(tempfile.gettempdir()),
                                             1., task=args.task, seed=0))
    with tempfile.TemporaryDirectory(prefix='twin-still-') as directory:
        backend = SapienBackend(scene, render=True, work_dir=directory)
        try:
            # Constructor reset() supplies the initial pose, with calibrated K
            # and optical pose from the same camera spec as the live main view.
            definition = next(camera for camera in backend.spec.cameras if camera.name == 'camera_3')
            camera = create_spec_camera(backend, definition)
            backend.scene.update_render()
            camera.take_picture()
            picture = color_to_rgb8(camera.get_picture('Color'))
            args.output.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(picture).save(args.output, format='PNG')
        finally:
            backend.close()
    print(args.output)


if __name__ == '__main__':
    main()
