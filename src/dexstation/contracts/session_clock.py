"""Platform clock validity and per-tick summary for sessions and episodes."""


class ClockStats:
    """Summarize control ticks and coalesce consecutive invalid intervals."""

    def __init__(self, run_id):
        self.run_id = run_id
        self.ticks = 0
        self.misses = 0
        self.intervals = []
        self.stats = {}

    def add(self, sample):
        self.ticks += 1
        for key, value in (
            ('tick_compute_s', sample['tick_compute_s']),
            ('lag_s', sample['lag_s']),
            ('command_age_s', max(sample['command_age_s'].values(), default=None)),
        ):
            if value is None:
                continue
            stat = self.stats.setdefault(key, dict(count=0, total=0., min=value, max=value))
            stat.update(count=stat['count']+1, total=stat['total']+value,
                        min=min(stat['min'], value), max=max(stat['max'], value))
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

    def summary(self):
        return {key: dict(count=s['count'], min=s['min'], max=s['max'],
                          mean=s['total']/s['count']) for key, s in self.stats.items()}

    def validity(self):
        status = 'invalid' if self.misses else 'valid' if self.ticks else 'unavailable'
        return dict(run_id=self.run_id, status=status, ticks=self.ticks,
                    deadline_misses=self.misses, invalid_intervals=[dict(i) for i in self.intervals])

