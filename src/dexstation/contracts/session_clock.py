"""Platform validity and realtime timing for sessions and episodes."""

from array import array
from collections import Counter
from statistics import quantiles


class ClockStats:
    """Summarize control ticks and the recording pipeline."""

    def __init__(self, run_id, rate_hz=60):
        self.run_id = run_id
        self.ticks = self.last_tick = 0
        self.first_tick = None
        self.recording_ticks = 0
        self.intervals = []
        self.last_breaks = {}
        self.stats = {}
        self.interval_ticks = max(1, round(rate_hz))
        self.time_scales = array('d')
        self.time_scale_intervals = []
        self.sim_duration_s = self.wall_duration_s = 0.
        self.pending_scale = []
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
        self.add_validity_tick(sample['tick'], sample['start_sim_time_s'],
                               sample['end_sim_time_s'], sample.get('input_breaks', ()))
        self._measure('tick_compute_s', sample['tick_compute_s'])
        self._measure('command_age_s', max(sample['command_age_s'].values(), default=None))
        wall, sim = sample['wall_duration_s'], sample['sim_duration_s']
        self.wall_duration_s += wall
        self.sim_duration_s += sim
        self.time_scales.append(sim / wall)
        self.pending_scale.append(sample)
        if len(self.pending_scale) == self.interval_ticks:
            self.time_scale_intervals.append(self._time_scale_interval())
            self.pending_scale.clear()
    def add_validity_tick(self, tick, start_s, end_s, breaks):
        self.ticks += 1
        self.last_tick = tick
        if self.first_tick is None:
            self.first_tick = tick
        for reason, channel in breaks:
            self.add_break(reason, tick, start_s, end_s, channel=channel)

    def add_break(self, reason, tick, start_sim_time_s, end_sim_time_s, *, channel=None, detail=None, last_tick=None):
        key = reason, channel
        interval = self.last_breaks.get(key)
        if interval is None or interval['last_tick'] + 1 != tick:
            interval = dict(reason=reason, first_tick=tick, count=0, start_sim_time_s=start_sim_time_s)
            if channel is not None:
                interval['channel'] = channel
            if detail is not None:
                interval['detail'] = detail
            self.intervals.append(interval)
            self.last_breaks[key] = interval
        end_tick = tick if last_tick is None else last_tick
        interval.update(last_tick=end_tick, count=interval['count']+end_tick-tick+1, end_sim_time_s=end_sim_time_s)

    @staticmethod
    def _scale_summary(wall, sim, scales):
        return dict(wall_duration_s=wall, sim_duration_s=sim, mean=sim / wall,
                    min=min(scales), p5=quantiles(scales, n=20, method='inclusive')[0]
                    if len(scales) > 1 else scales[0])

    def _time_scale_interval(self):
        samples = self.pending_scale
        first, last = samples[0], samples[-1]
        return dict(first_tick=first['tick'], last_tick=last['tick'], ticks=len(samples),
                    start_sim_time_s=first['start_sim_time_s'], end_sim_time_s=last['end_sim_time_s'],
                    **self._scale_summary(sum(s['wall_duration_s'] for s in samples),
                                          sum(s['sim_duration_s'] for s in samples),
                                          self.time_scales[-len(samples):]))

    def time_scale(self):
        if not self.ticks:
            return None
        intervals = list(self.time_scale_intervals)
        if self.pending_scale:
            intervals.append(self._time_scale_interval())
        return dict(ticks=self.ticks, interval_ticks=self.interval_ticks, intervals=intervals,
                    **self._scale_summary(self.wall_duration_s, self.sim_duration_s, self.time_scales))

    def time_scale_status(self):
        if self.ticks:
            return dict(ticks=self.ticks, mean=self.sim_duration_s / self.wall_duration_s,
                        latest_interval=self.time_scale_intervals[-1] if self.time_scale_intervals else None)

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
        status = 'invalid' if self.intervals else 'valid' if self.ticks else 'unavailable'
        return dict(run_id=self.run_id, status=status, ticks=self.ticks,
                    invalid_intervals=[dict(i) for i in self.intervals])


def normalize_legacy_validity(manifest):
    """Expose historical deadline accounting without turning it into a data defect."""
    validity = manifest.get('platform_validity')
    if not validity or 'deadline_misses' not in validity:
        return
    misses = validity.pop('deadline_misses')
    intervals = validity.get('invalid_intervals', [])
    deadline = [i for i in intervals if i['reason'] == 'realtime_deadline_miss']
    remaining = [i for i in intervals if i['reason'] != 'realtime_deadline_miss']
    if misses or deadline:
        validity['legacy_deadline_accounting'] = dict(count=misses, intervals=[
            {k: v for k, v in interval.items() if k != 'reason'} for interval in deadline])
        if validity['status'] == 'invalid' and misses and not remaining:
            validity['status'] = 'valid'
    validity['invalid_intervals'] = remaining
