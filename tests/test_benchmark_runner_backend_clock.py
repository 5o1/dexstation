"""Exercise the unchanged backend clock with a fake, nonphysical scene."""
from collections import Counter
from types import SimpleNamespace

from dexstation.backends.sapien_physics import CollectionSapienBackend
from dexstation.task_plugins.xbox_gamepad_v3_4.benchmark.runner.plant import LockstepPlant


def backend():
    b=CollectionSapienBackend.__new__(CollectionSapienBackend)
    b._ticks=0;b._requested_time=0.;b.motion=None;b.robots={}
    b.scene=SimpleNamespace(step=lambda:None)
    b._has_robot_contact=lambda:False
    return b


def test_absolute_requests_preserve_every_backend_substep():
    raw=backend();counts=Counter()
    for _ in range(113867):
        prior=raw._ticks;raw.step(.001);counts[raw._ticks-prior]+=1
    assert counts=={1:113863,0:2,2:2}  # Negative control: the existing accumulator.
    exact=backend();plant=LockstepPlant(exact)
    for tick in range(1,113868):
        prior=exact._ticks
        plant.step(.001)
        assert exact._ticks-prior==1
        assert exact._ticks==tick==plant.tick
