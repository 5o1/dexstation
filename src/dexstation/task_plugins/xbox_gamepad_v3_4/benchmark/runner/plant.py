"""Request exactly one existing backend substep on an absolute runner grid."""


class LockstepPlant:
    def __init__(self, backend, physics_dt=.001):
        self.backend, self.physics_dt = backend, physics_dt
        self.tick = backend._ticks

    def observe(self):
        return self.backend.observe()

    def apply(self, commands):
        return self.backend.apply(commands)

    def step(self, dt):
        if dt != self.physics_dt:
            raise ValueError('the runner must use the declared fixed physics interval')
        target = (self.tick+1)*self.physics_dt
        # step(dt) accumulates requested time before integrating fixed 1 ms
        # substeps. Compensate the request increment, not the physics timestep.
        self.backend.step(target-self.backend._requested_time)
        self.tick += 1
        if self.backend._ticks != self.tick:
            raise RuntimeError('backend did not integrate exactly one runner physics tick')
