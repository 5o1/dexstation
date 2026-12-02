"""Platform clock validity and per-tick summary for sessions and episodes."""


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
        if sample['deadline_ns'] is not None:
            self.recording_ticks += 1
            if sample['missed']:
                self.recording_misses += 1
                self._miss('recording_frame_miss', sample)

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
