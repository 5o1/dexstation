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
