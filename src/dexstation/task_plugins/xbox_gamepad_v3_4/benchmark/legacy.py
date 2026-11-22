"""Pure conversion of the legacy Timeline/task_steps clock, without robot imports."""
from .revelation import Event


def events_from_legacy(task_set_json: dict) -> list[Event]:
    """Convert all tasks in the requested cycles.

    ``benchmark_clock`` is evaluator metadata, not controller scoring labels:
    ``origin_s`` is Timeline.start(t), ``cycles`` is the finite replay count.
    Defaults (origin 0, one cycle) are the named legacy-clock-v1 conversion
    convention. Looping legacy controllers require an explicit finite count.
    Floating-point additions intentionally mirror Timeline and task_steps.
    """
    from .profiles import load_profile
    defaults = load_profile()['legacy_clock']
    clock = task_set_json.get('benchmark_clock', {})
    origin = float(clock.get('origin_s', defaults['origin_s']))
    cycles = clock.get('cycles', defaults['cycles'])
    if not isinstance(cycles, int) or isinstance(cycles, bool) or cycles < 1:
        raise ValueError('cycles must be a positive integer')
    gap = float(task_set_json.get('gap_s', defaults['missing_gap_s']))
    if gap < 0:
        raise ValueError('negative legacy gap')
    result = []
    for cycle in range(cycles):
        for ti, task in enumerate(task_set_json['tasks']):
            onsets = {}
            for si, step in enumerate(task['steps']):
                group = onsets.setdefault(step['t'], f'c{cycle}:t{ti}:g{len(onsets)}')
                control = step['control']
                action = 'pull' if control in ('lt', 'rt') else (
                    'click' if control in ('l3', 'r3') else step['action'])
                result.append(Event(f'c{cycle}:t{ti}:s{si}', group, control, action,
                                    origin + step['t'], origin + step['t'] + step['duration'],
                                    step.get('direction'), step.get('amount', 1.0)))
            origin = origin + task['duration'] + gap
    return result


def started_task_prefix(task_set_json, *, origin_s, capture_end_s, tail_s):
    """Reconstruct all tasks started before capture ended, retaining whole tasks.

    This retrospective prefix is not an evaluator-owned, predeclared schedule.
    It includes unobserved steps of the final started task and its release tail.
    Controller result labels never determine task inclusion or expected times.
    """
    import math
    if not all(math.isfinite(v) for v in (origin_s, capture_end_s, tail_s)):
        raise ValueError('prefix clock values must be finite')
    if origin_s < 0 or capture_end_s <= origin_s or tail_s <= 0:
        raise ValueError('invalid prefix interval')
    if not task_set_json['tasks']:
        raise ValueError('legacy catalog must contain tasks')
    from .profiles import load_profile
    gap = float(task_set_json.get('gap_s', load_profile()['legacy_clock']['missing_gap_s']))
    if gap < 0 or not math.isfinite(gap):
        raise ValueError('invalid legacy gap')
    cursor, cycle, windows = origin_s, 0, []
    while cursor < capture_end_s:
        for ti, task in enumerate(task_set_json['tasks']):
            if cursor >= capture_end_s:
                break
            duration = float(task['duration'])
            if not math.isfinite(duration) or duration <= 0:
                raise ValueError('invalid legacy task duration')
            windows.append(dict(id=f'c{cycle}:t{ti}', start_s=cursor,
                                end_s=cursor + duration,
                                step_ids=[f'c{cycle}:t{ti}:s{si}' for si in range(len(task['steps']))]))
            cursor = cursor + duration + gap
        cycle += 1
    doc = dict(task_set_json, benchmark_clock=dict(origin_s=origin_s, cycles=cycle))
    included = {sid for task in windows for sid in task['step_ids']}
    events = [e for e in events_from_legacy(doc) if e.id in included]
    end_s = max(max(t['end_s'] for t in windows), max(e.end_s for e in events) + tail_s)
    return events, windows, end_s


def check_archived_step_times(records, events, *, tolerance_s):
    """Check archived labels against independently reconstructed expected times.

    Labels are used only for this consistency diagnostic. Their times never
    change the origin, expected events, capture prefix, or benchmark denominator.
    Repeated task/step indices are disambiguated by their archived cycle order.
    """
    expected = {e.id: e for e in events}
    cycle, previous, rows = 0, None, []
    for record in records:
        ti, si = map(int, record['step'].split('.'))
        key = (ti, si)
        if previous is not None and key <= previous:
            cycle += 1
        previous = key
        event = expected[f'c{cycle}:t{ti}:s{si}']
        start_error = record['start'] - event.start_s
        end_error = record['end'] - event.end_s
        rows.append(dict(step_id=event.id, expected_start_s=event.start_s,
                         expected_end_s=event.end_s, archived_start_s=record['start'],
                         archived_end_s=record['end'], start_error_s=start_error,
                         end_error_s=end_error,
                         passed=abs(start_error) <= tolerance_s and abs(end_error) <= tolerance_s))
    return dict(checked_steps=len(rows), tolerance_s=tolerance_s,
                passed=all(r['passed'] for r in rows),
                max_start_error_s=max((abs(r['start_error_s']) for r in rows), default=0.),
                max_end_error_s=max((abs(r['end_error_s']) for r in rows), default=0.), rows=rows)
