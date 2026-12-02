"""Platform clock validity and per-tick summary for sessions and episodes."""


from array import array
from collections import Counter
from statistics import quantiles


class ClockStats:
    """Summarize control ticks and the recording pipeline."""

    def __init__(self, run_id):
        self.run_id = run_id
        self.ticks = 0
        self.misses = 0
        self.recording_ticks = 0
        self.intervals = []
        self.stats = {}
        self.queue_capacity = None
        self.queue_occupancy = Counter()
        self.recording_durations = {key: array('d') for key in
            ('queue_wait_s', 'apply_to_frame_ready_s', 'apply_to_encode_queue_s')}

    def _measure(self, key, value):
        if value is None:
            return
        stat = self.stats.setdefault(key, dict(count=0, total=0., min=value, max=value))
        stat.update(count=stat['count']+1, total=stat['total']+value,
                    min=min(stat['min'], value), max=max(stat['max'], value))

    def add(self, sample):
        self.ticks += 1
        self._measure('tick_compute_s', sample['tick_compute_s'])
        self._measure('lag_s', sample['lag_s'])
        self._measure('command_age_s', max(sample['command_age_s'].values(), default=None))
        if sample['deadline_missed']:
            self.misses += 1
            tick = sample['tick']
            if not self.intervals or self.intervals[-1]['last_tick'] != tick-1:
                self.intervals.append(dict(reason='realtime_deadline_miss',
                    first_tick=tick, last_tick=tick, count=0,
                    start_sim_time_s=sample['start_sim_time_s']))
            interval = self.intervals[-1]
            interval.update(last_tick=tick, count=interval['count']+1,
                            end_sim_time_s=sample['end_sim_time_s'])

    def add_recording(self, sample):
        for key, value in sample['timings'].items():
            self._measure(key, value)
        self._measure('recording_queue_wait_s', sample['queue_wait_s'])
        if not sample['realtime']:
            return
        self.recording_ticks += 1
        self.queue_capacity = sample['queue_capacity']
        occupancy = sample['queue_occupancy']
        self.queue_occupancy[occupancy] += 1
        for key, values in self.recording_durations.items():
            values.append(sample[key])

    def recording_pipeline(self):
        if not self.recording_ticks:
            return None
        result = dict(queue_capacity=self.queue_capacity, queue_occupancy_counts={
            str(i): self.queue_occupancy[i] for i in range(self.queue_capacity + 1)})
        for key, values in self.recording_durations.items():
            cuts = quantiles(values, n=20, method='inclusive') if len(values) > 1 else [values[0]] * 19
            result[key] = dict(p50=cuts[9], p95=cuts[18], max=max(values))
        return result

    def summary(self):
        return {key: dict(count=s['count'], min=s['min'], max=s['max'],
                          mean=s['total']/s['count']) for key, s in self.stats.items()}

    def validity(self):
        status = 'invalid' if self.misses else 'valid' if self.ticks else 'unavailable'
        return dict(run_id=self.run_id, status=status, ticks=self.ticks,
                    deadline_misses=self.misses, invalid_intervals=[dict(i) for i in self.intervals])
