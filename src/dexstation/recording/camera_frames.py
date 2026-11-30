"""Store original camera frames in the declaring recording layer."""

from pathlib import Path
import re


def store_images(episode, directory, step, frames):
    images = {}
    for name, (png, metadata) in frames.items():
        if not re.fullmatch(r'[a-zA-Z0-9_][a-zA-Z0-9_.-]*', name):
            raise ValueError(f'Invalid recording camera name: {name}')
        target = episode / directory / name / f'{step:06d}.png'
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(png)
        images[name] = dict(path=target.relative_to(episode).as_posix(), metadata=metadata)
    return images


def check_images(episode, images, directory):
    root = (episode / directory).resolve()
    for image in images.values():
        target = (episode / Path(image['path'])).resolve()
        if not target.is_relative_to(root) or not target.is_file():
            raise ValueError('Camera image is missing or outside its recording layer')
