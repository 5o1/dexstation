"""Platform clock validity and per-tick summary for sessions and episodes."""


from array import array
from collections import Counter
from statistics import quantiles


class ClockStats:
    """Summarize control ticks and coalesce consecutive misses per reason."""

    def __init__(self, run_id):
        self.run_id = run_id
        self.ticks = 0
        self.misses = 0
        self.recording_ticks = 0
        self.recording_misses = 0
        self.intervals = {}
        self.stats = {}
        self.queue_capacity = None
        self.queue_occupancy = Counter()
        self.recording_latencies = {key: array('d') for key in
                                    ('apply_to_frame_ready_s', 'apply_to_encode_queue_s')}

    def _measure(self, key, value):
        if value is None:
            return
        stat = self.stats.setdefault(key, dict(count=0, total=0., min=value, max=value))
        stat.update(count=stat['count']+1, total=stat['total']+value,
                    min=min(stat['min'], value), max=max(stat['max'], value))

    def _miss(self, reason, sample):
        tick = sample['tick']
        intervals = self.intervals.setdefault(reason, [])
        if not intervals or intervals[-1]['last_tick'] != tick-1:
            intervals.append(dict(reason=reason, first_tick=tick, last_tick=tick, count=0,
                                  start_sim_time_s=sample['start_sim_time_s']))
        interval = intervals[-1]
        interval.update(last_tick=tick, count=interval['count']+1,
                        end_sim_time_s=sample['end_sim_time_s'])

    def add(self, sample):
        self.ticks += 1
        self._measure('tick_compute_s', sample['tick_compute_s'])
        self._measure('lag_s', sample['lag_s'])
        self._measure('command_age_s', max(sample['command_age_s'].values(), default=None))
        if sample['deadline_missed']:
            self.misses += 1
            self._miss('realtime_deadline_miss', sample)

    def add_recording(self, sample):
        for key, value in sample['timings'].items():
            self._measure(key, value)
        if not sample['realtime']:
            return
        self.recording_ticks += 1
        self.queue_capacity = sample['queue_capacity']
        occupancy = sample['queue_occupancy']
        self.queue_occupancy[occupancy] += 1
        for key, values in self.recording_latencies.items():
            values.append(sample[key])
        if occupancy == self.queue_capacity:
            self.recording_misses += 1
            self._miss('recording_frame_miss', sample)

    def recording_pipeline(self):
        if not self.recording_ticks:
            return None
        result = dict(queue_capacity=self.queue_capacity, queue_occupancy_counts={
            str(i): self.queue_occupancy[i] for i in range(self.queue_capacity + 1)})
        for key, values in self.recording_latencies.items():
            cuts = quantiles(values, n=20, method='inclusive') if len(values) > 1 else [values[0]] * 19
            result[key] = dict(p50=cuts[9], p95=cuts[18], max=max(values))
        return result

    def summary(self):
        return {key: dict(count=s['count'], min=s['min'], max=s['max'],
                          mean=s['total']/s['count']) for key, s in self.stats.items()}

    def validity(self):
        status = 'invalid' if self.misses or self.recording_misses else 'valid' if self.ticks else 'unavailable'
        intervals = sorted((dict(interval) for group in self.intervals.values() for interval in group),
                           key=lambda interval: interval['first_tick'])
        result = dict(run_id=self.run_id, status=status, ticks=self.ticks, deadline_misses=self.misses,
                      invalid_intervals=intervals)
        if self.recording_ticks:
            result.update(recording_ticks=self.recording_ticks, recording_frame_misses=self.recording_misses)
        return result
