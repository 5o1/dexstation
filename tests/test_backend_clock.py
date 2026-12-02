"""Exercise real backend step methods with fake scenes and no native runtime."""
from fractions import Fraction
import json
import random
from types import SimpleNamespace

import numpy as np
import pytest

from dexstation.backends import sapien_physics, sapien_render


def fake_robot():
    return SimpleNamespace(
        compute_passive_force=lambda **kwargs: [], set_qf=lambda force: None,
        get_qpos=lambda: np.zeros(1), get_qvel=lambda: np.zeros(1),
        set_qpos=lambda q: None, set_qvel=lambda q: None,
    )


def backend(kind):
    cls = (sapien_physics.CollectionSapienBackend if kind == 'physics'
           else sapien_render.SapienBackend)
    result = cls.__new__(cls)
    # Also exercise compatibility with legacy numeric clock initialization.
    result._ticks = 0
    result._requested_time = 0.0
    result.time = 0.0
    result.scene = SimpleNamespace(calls=0)
    def step():
        result.scene.calls += 1
    result.scene.step = step
    result.motion = None
    result.robots = {}
    result.robot = fake_robot()
    result.right_robot = None
    result._has_robot_contact = lambda: False
    return result


def counts(plant, durations):
    result = []
    for dt in durations:
        before = plant.scene.calls
        plant.step(dt)
        result.append(plant.scene.calls - before)
    return result


def test_b3_every_call_runs_one_substep():
    plant = backend('physics')
    observed = counts(plant, [0.001] * 113867)
    anomalies = [(i, count) for i, count in enumerate(observed, 1) if count != 1]
    assert anomalies == []
    assert plant._ticks == 113867
    assert plant._requested_time == Fraction(113867, 1000)


def test_sapien_contact_checks_all_substeps_and_requires_robot_penetration():
    plant = backend('physics')
    del plant._has_robot_contact
    robot, environment = object(), object()
    plant._robot_entities = {robot}

    def contact(entity, *distances):
        return SimpleNamespace(bodies=[SimpleNamespace(entity=entity)],
                               points=[SimpleNamespace(separation=d) for d in distances])

    observations = [
        [contact(environment, -.1), contact(robot, .001)],
        [contact(robot, .001, -0.)],
        [contact(robot, .002)],
        [contact(environment, -.1)],
        [contact(environment, float('nan'))],
    ]
    plant.scene.get_contacts = lambda: observations[plant.scene.calls - 1]
    plant.step(.003)
    assert plant._robot_contact
    assert not plant._has_robot_contact()
    plant.step(.001)
    assert not plant._robot_contact
    with pytest.raises(ValueError, match='contact distance must be finite'):
        plant.step(.001)


@pytest.mark.parametrize('kind', ['physics', 'render'])
def test_random_integer_multiples_run_exactly_n_substeps(kind):
    plant = backend(kind)
    module = sapien_physics if kind == 'physics' else sapien_render
    rng = random.Random(20261122)
    expected = [rng.randint(1, 50) for _ in range(5000)]
    observed = counts(plant, [n * module.PHYSICS_DT for n in expected])
    assert observed == expected
    assert plant._ticks == sum(expected)
    assert plant._requested_time == sum(expected) * Fraction(module.PHYSICS_DT).limit_denominator(10**9)
    if kind == 'render':
        assert plant.time == plant._ticks * module.PHYSICS_DT


@pytest.mark.parametrize('kind, rate, pattern', [
    ('physics', 60, [16, 17, 17]),
    ('render', 100, [2, 2, 3, 2, 3]),
])
def test_fractional_duration_carries_in_a_deterministic_pattern(kind, rate, pattern):
    plant = backend(kind)
    observed = counts(plant, [1 / rate] * rate)
    assert observed == pattern * (rate // len(pattern))
    assert sum(observed) == (1000 if kind == 'physics' else 240)
    assert plant._requested_time == Fraction(1)


@pytest.mark.parametrize('kind', ['physics', 'render'])
def test_tiny_duration_waits_for_a_whole_tick(kind):
    plant = backend(kind)
    module = sapien_physics if kind == 'physics' else sapien_render
    for dt in (0, -0.001, float('nan'), float('inf'), -float('inf')):
        with pytest.raises(ValueError, match='finite and positive'):
            plant.step(dt)
        assert plant.scene.calls == 0
        assert plant._ticks == 0
        assert plant._requested_time == 0
    observed = counts(plant, [module.PHYSICS_DT / 2] * 16000)
    assert observed == [0, 1] * 8000
    assert plant._ticks == 8000


@pytest.mark.parametrize('kind', ['physics', 'render'])
def test_mixed_caller_rates_share_one_exact_clock(kind):
    plant = backend(kind)
    module = sapien_physics if kind == 'physics' else sapien_render
    period = Fraction(module.PHYSICS_DT).limit_denominator(10**9)
    rng = random.Random(60)
    durations = [rng.choice([0.001, 1 / 60, 1 / 240]) for _ in range(3000)]
    requested = Fraction(0)
    previous_tick = 0
    expected = []
    for dt in durations:
        requested += Fraction(dt).limit_denominator(10**9)
        tick = requested // period
        expected.append(tick - previous_tick)
        previous_tick = tick
    assert counts(plant, durations) == expected
    assert plant._requested_time == requested


@pytest.mark.parametrize('runtime_scene', [False, True], ids=['legacy', 'runtime'])
@pytest.mark.parametrize('dt, split', [
    (0.001, 11620), (0.001, 17985), (0.001, 39346), (0.001, 76032),
    (1 / 60, 1),
])
def test_numeric_snapshot_restore_preserves_exact_carry(runtime_scene, dt, split):
    uninterrupted = backend('physics')
    counts(uninterrupted, [dt] * split)
    expected_time = Fraction(dt).limit_denominator(10**9) * split
    # Supply just the fake snapshot surfaces after advancing the clock.
    def snapshot_surfaces(plant):
        plant.runtime_scene = SimpleNamespace() if runtime_scene else None
        plant.robots = {side: fake_robot() for side in ('left', 'right')}
        plant.gamepad = SimpleNamespace(articulation=fake_robot())
        plant.objects = {}
        plant.applied_reference = {}
        plant._reset_robot_pose = lambda: None
        plant._apply_targets = lambda commands: None
        plant.motion = SimpleNamespace(snapshot=lambda: {}, restore=lambda state: None,
                                       commands=lambda: [])
    snapshot_surfaces(uninterrupted)
    serialized = json.dumps(uninterrupted.snapshot_motion_state())
    snapshot = json.loads(serialized)
    clock_state = snapshot['workbench'] if runtime_scene else snapshot
    assert type(clock_state['requested_time']) is float
    assert type(clock_state['ticks']) is int
    restored = backend('physics')
    snapshot_surfaces(restored)
    restored.restore_motion_state(snapshot)
    assert restored._requested_time == expected_time
    assert restored._ticks == uninterrupted._ticks
    for plant in (uninterrupted, restored):
        plant.robots = {}
        plant.motion = None
    continuation = [dt] * 6
    observed = counts(restored, continuation)
    assert observed == counts(uninterrupted, continuation)
    assert observed == ([1] * 6 if dt == 0.001 else [17, 17, 16, 17, 17, 16])
    assert restored._requested_time == uninterrupted._requested_time
