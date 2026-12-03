"""Worked example of publishing and recording a task-defined measurement."""
import csv


def observe(context, observation):
    pose = observation.object_poses.get('cube')
    if pose is not None:
        context.topics.publish('tabletop/cube_height_m', float(pose[2]))


class CubeHeightCsv:
    def open(self, episode_dir, spec):
        return CubeHeightWriter(spec.directory / 'cube_height.csv')


class CubeHeightWriter:
    def __init__(self, path):
        self.stream = path.open('x', encoding='utf-8', newline='')
        self.csv = csv.writer(self.stream)
        self.csv.writerow(('sim_time_s', 'monotonic_ns', 'height_m'))

    def write(self, sample):
        self.csv.writerow((sample.stamp.sim_time_s, sample.stamp.monotonic_ns, sample.value))

    def close(self):
        self.stream.close()
