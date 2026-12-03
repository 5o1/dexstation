"""Task-declared streams. Encoding and disk I/O belong to the episode worker."""
from dataclasses import asdict
from importlib import import_module
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from queue import Full, Queue
from threading import Lock, Thread

import numpy as np


class JsonlEncoder:
    @staticmethod
    def open(episode_dir, spec):
        return JsonlWriter(spec.directory / 'samples.jsonl')


class JsonlWriter:
    def __init__(self, path):
        self.stream = path.open('x', encoding='utf-8')

    def write(self, sample):
        from dexstation.recording.episode import _json
        self.stream.write(_json(dict(topic=sample.topic, stamp=asdict(sample.stamp),
                                     value=sample.value)) + '\n')

    def close(self):
        self.stream.close()


class NpzEncoder:
    @staticmethod
    def open(episode_dir, spec):
        return NpzWriter(spec.directory, spec.options.get('chunk_size', 128))


class NpzWriter:
    def __init__(self, directory, chunk_size):
        if type(chunk_size) is not int or chunk_size < 1:
            raise ValueError('npz chunk_size must be a positive integer')
        self.directory = directory
        self.chunk_size = chunk_size
        self.samples = []
        self.chunk = 0
        self.layout = None

    def write(self, sample):
        value = np.asarray(sample.value)
        if value.dtype.kind not in 'biufc':
            raise ValueError('npz expects numeric or boolean arrays')
        layout = (value.shape, value.dtype)
        if self.layout is None:
            self.layout = layout
        if layout != self.layout:
            raise ValueError('npz sample shape and dtype must match the first sample')
        self.samples.append((sample, value))
        if len(self.samples) == self.chunk_size:
            self.flush()

    def flush(self):
        if self.samples:
            samples, values = zip(*self.samples)
            np.savez(self.directory / f'{self.chunk:06d}.npz', values=np.stack(values),
                     topic=np.array([s.topic for s in samples]),
                     sim_time_s=np.array([np.nan if s.stamp.sim_time_s is None else s.stamp.sim_time_s
                                          for s in samples], dtype=np.float64),
                     monotonic_ns=np.array([s.stamp.monotonic_ns for s in samples], dtype=np.int64))
            self.samples.clear()
            self.chunk += 1

    def close(self):
        self.flush()


class EncoderRegistry:
    def __init__(self):
        self._factories = {'jsonl': JsonlEncoder, 'npz': NpzEncoder}

    def register_encoder(self, name, factory):
        self._factories[name] = factory

    def resolve(self, name):
        if name in self._factories:
            return self._factories[name]
        module, separator, symbol = name.partition(':')
        if not separator:
            raise ValueError(f'Unknown recording encoder {name!r}')
        return getattr(import_module(module), symbol)


class TaskStreams:
    def __init__(self, episode, declaration, topics, registry, *, queue_size=256, ros_factory=None):
        self.episode = Path(episode)
        self.topics = topics
        self.registry = registry
        self.queue = Queue(maxsize=queue_size)
        self.lock = Lock()
        self.accepting = True
        self.unsubscribe = []
        self.ros = None
        self.ros_error = None
        self.specs = []
        self.stats = []
        for source in ('topics', 'ros2'):
            for entry in declaration.get(source, []):
                relative = f'streams/{len(self.specs):03d}'
                spec = SimpleNamespace(topic=entry['topic'], encoder=entry['encoder'],
                                       options=entry.get('options', {}), type=entry.get('type'),
                                       directory=self.episode / relative)
                i = len(self.specs)
                self.specs.append(spec)
                self.stats.append(dict(source=source, **entry, directory=relative,
                                       written=0, dropped=0, error=None))
                if source == 'topics':
                    self.unsubscribe.append(topics.subscribe(spec.topic, partial(self.enqueue, i)))

        self.thread = Thread(target=self.run, name='task-encoders', daemon=True)
        self.thread.start()
        ros_specs = [(i, spec) for i, spec in enumerate(self.specs) if spec.type is not None]
        if ros_specs:
            from dexstation.recording.ros2 import RosSubscriptions
            try:
                self.ros = (ros_factory or RosSubscriptions)(ros_specs, topics, self.enqueue)
            except Exception as exc:
                self.ros_error = self.describe(exc)

    @staticmethod
    def describe(exc):
        return f'{type(exc).__name__}: {exc}'

    def enqueue(self, index, sample):
        with self.lock:
            if self.accepting:
                try:
                    self.queue.put_nowait((index, sample))
                except Full:
                    self.stats[index]['dropped'] += 1

    def run(self):
        writers = {}
        for index, spec in enumerate(self.specs):
            try:
                spec.directory.mkdir(parents=True)
                factory = self.registry.resolve(spec.encoder)
                if isinstance(factory, type) or not hasattr(factory, 'open'):
                    factory = factory()
                writers[index] = factory.open(self.episode, spec)
            except Exception as exc:
                self.stats[index]['error'] = self.describe(exc)
        while (item := self.queue.get()) is not None:
            index, sample = item
            if index in writers and self.stats[index]['error'] is None:
                try:
                    writers[index].write(sample)
                    self.stats[index]['written'] += 1
                except Exception as exc:
                    self.stats[index]['error'] = self.describe(exc)
        for index, writer in writers.items():
            try:
                writer.close()
            except Exception as exc:
                stat = self.stats[index]
                error = self.describe(exc)
                stat['error'] = f"{stat['error']}, {error}" if stat['error'] else error

    def close(self):
        with self.lock:
            self.accepting = False
        for unsubscribe in self.unsubscribe:
            unsubscribe()
        if self.ros is not None:
            try:
                self.ros.close()
            except Exception as exc:
                self.ros_error = self.describe(exc)
        self.queue.put(None)
        self.thread.join()
        return dict(streams=self.stats, ros2_error=self.ros_error)
