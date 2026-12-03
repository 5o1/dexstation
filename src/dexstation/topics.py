"""In-process topics shared by a collection controller, its task, and its sources."""
from collections import deque
from copy import deepcopy
from fnmatch import fnmatchcase
import logging
from threading import Lock
import time

from dexstation.contracts.task_recording import TopicSample, TopicStamp


class TopicBus:
    """Callbacks run on the publisher's thread. Treat delivered values as read-only."""

    def __init__(self):
        self._lock = Lock()
        self._latest = {}
        self._arrival_times = {}
        self._subscriptions = {}
        self._sim_time_s = None

    def set_sim_time(self, sim_time_s):
        with self._lock:
            self._sim_time_s = sim_time_s

    def stamp(self):
        with self._lock:
            return TopicStamp(self._sim_time_s, time.monotonic_ns())

    def publish(self, topic, value, *, stamp=None):
        if not isinstance(topic, str) or not topic:
            raise ValueError('A topic needs a nonempty name')
        value = deepcopy(value)
        with self._lock:
            now = time.monotonic_ns()
            sample = TopicSample(topic, value, stamp or TopicStamp(self._sim_time_s, now))
            self._latest[topic] = sample
            times = self._arrival_times.setdefault(topic, deque(maxlen=256))
            times.append(now)
            callbacks = [callback for pattern, callback in self._subscriptions.values()
                         if fnmatchcase(topic, pattern)]
        for callback in callbacks:
            try:
                callback(sample)
            except Exception:
                logging.exception('Topic subscriber failed for %s', topic)
        return sample

    def subscribe(self, topic_or_pattern, callback):
        """Subscribe to future samples and return an idempotent unsubscribe function."""
        key = object()
        with self._lock:
            self._subscriptions[key] = (topic_or_pattern, callback)

        def unsubscribe():
            with self._lock:
                self._subscriptions.pop(key, None)

        return unsubscribe

    def latest(self, topic):
        with self._lock:
            return self._latest.get(topic)

    def list(self):
        with self._lock:
            now = time.monotonic_ns()
            rows = []
            for name, sample in sorted(self._latest.items()):
                times = self._arrival_times[name]
                while times and now - times[0] > 1_000_000_000:
                    times.popleft()
                interval = times[-1] - times[0] if len(times) > 1 else 0
                rate = (len(times) - 1) * 1e9 / interval if interval else 0.
                rows.append(dict(name=name, last_stamp=dict(sim_time_s=sample.stamp.sim_time_s,
                                                            monotonic_ns=sample.stamp.monotonic_ns),
                                 rate_hz=rate))
            return rows
