"""Zero-margin collision queries for targets and interpolated rollout motion."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from dexstation.control.workspace_limits import (
    RobotGeometry, _collision_triangles, _declared_hand_triangles,
)
from dexstation.model.physics import frame_only_links
from dexstation.model.spec import pose_to_matrix

from .collision_geometry import Mesh, PlacedMesh, box_distance, box_gap, box_mesh, mesh_distance


class RobotCollision:
    def __init__(self, spec, side, hand, *, moving):
        self.model = RobotGeometry(spec, side)
        self.hand = hand
        excluded = set(frame_only_links(spec, side))

        def pieces(path, names=None):
            return {link.get("name"): [_collision_triangles(node, Path(path).parent)
                                       for node in link.findall("collision")]
                    for link in ET.parse(path).findall("link")
                    if link.findall("collision") and (names is None or link.get("name") in names)}

        chain = self.model.chain.joints
        first = next(i for i, joint in enumerate(chain) if joint["type"] != "fixed")
        links = {joint["child"] for joint in (chain[first:] if moving else chain)}
        if not moving:
            links.add(self.model.arm.base_link)
        parts = pieces(self.model.arm.urdf, links - excluded)
        hand_parts = _declared_hand_triangles(self.model.hand.urdf)
        if hand_parts is None:
            hand_parts = pieces(self.model.hand.urdf)
        self.hand_names = set(hand_parts) - excluded
        parts.update({name: hand_parts[name] for name in hand_parts if name in self.hand_names})
        self.meshes = {name: Mesh(data) for name, data in parts.items()}
        self.reach = self._reach(chain, parts)

    def _reach(self, chain, parts):
        """Bound point displacement by a weighted sum of arm joint changes."""
        path = {}
        pivots = []
        distance = 0.
        for joint in chain:
            distance += np.linalg.norm(joint["origin"][:3, 3])
            if joint["type"] in ("continuous", "revolute"):
                pivots.append(distance)
            elif joint["type"] != "fixed":
                raise ValueError("Collision interpolation requires a revolute arm")
            path[joint["child"]] = (distance, len(pivots))
        palm = distance + np.linalg.norm(self.model.mount[:3, 3])
        path[self.model.hand.root_link] = (palm, len(pivots))
        hand_at_zero = self.model.frames(np.zeros(len(pivots)), self.hand)[1]
        for name in self.hand_names:
            offset = np.linalg.norm(hand_at_zero[name][:3, 3] -
                                    hand_at_zero[self.model.hand.root_link][:3, 3])
            path[name] = (palm + offset, len(pivots))
        reach = np.zeros(len(pivots))
        for name, triangles in parts.items():
            distance, n = path.get(name, (0., 0))
            radius = max(np.linalg.norm(piece, axis=2).max() for piece in triangles)
            reach[:n] = np.maximum(reach[:n], distance + radius - np.asarray(pivots[:n]))
        return reach

    def place(self, q):
        arm, hand = self.model.frames(q, self.hand)
        frames = {**arm, **hand}
        return {name: PlacedMesh(mesh, frames[name]) for name, mesh in self.meshes.items()}


class CollisionChecks:
    """Compare the moving links with three independently enabled fixed groups."""

    def __init__(self, spec, side, arms, hands, obstacles, *, hand_table, hand_hand, extra_obstacles):
        self.switches = dict(hand_table=hand_table, hand_hand=hand_hand, extra_obstacles=extra_obstacles)
        self.pairs = tuple(pair for pair, enabled in self.switches.items() if enabled)
        self.reach = np.zeros(len(arms[side]))
        self.fixed = {pair: [] for pair in self.pairs}
        if not self.pairs:
            return
        self.moving = RobotCollision(spec, side, hands[side], moving=True)
        self.reach = self.moving.reach
        held = "right" if side == "left" else "left"
        if hand_hand:
            fixed = RobotCollision(spec, held, hands[held], moving=False)
            self.fixed["hand_hand"] = [(mesh, None) for mesh in fixed.place(arms[held]).values()]
        if hand_table:
            half = np.asarray(spec.table.half_extents)
            self.fixed["hand_table"] = [(PlacedMesh(box_mesh(half), pose_to_matrix(spec.table.pose)), half)]
        if extra_obstacles:
            for obstacle in obstacles:
                half = np.asarray(obstacle["size_m"], float) / 2
                if half.shape != (3,) or not np.isfinite(half).all() or np.any(half <= 0.):
                    raise ValueError(f"Invalid box size for {obstacle['name']}")
                pose = pose_to_matrix(obstacle["pose_world"])
                self.fixed["extra_obstacles"].append((PlacedMesh(box_mesh(half), pose), half))

    def distances(self, q, cap=np.inf):
        if not self.pairs:
            return {}
        moving = self.moving.place(q)
        result = {}
        for pair, fixed in self.fixed.items():
            if not fixed:
                result[pair] = None
                continue
            parts = [mesh for name, mesh in moving.items()
                     if pair != "hand_table" or name in self.moving.hand_names]
            if not parts:
                result[pair] = None
                continue
            lo, hi = (np.stack([getattr(part, attr) for part in parts]) for attr in ("lo", "hi"))
            fixed_lo, fixed_hi = (np.stack([getattr(mesh, attr) for mesh, _ in fixed])
                                  for attr in ("lo", "hi"))
            aabb = box_gap(lo[:, None], hi[:, None], fixed_lo, fixed_hi)
            best = cap
            for index in np.argsort(aabb, axis=None):
                i, j = np.unravel_index(index, aabb.shape)
                if aabb[i, j] > best:
                    break
                target, half = fixed[j]
                if half is None:
                    best = mesh_distance(parts[i], target, best)
                else:
                    best = box_distance(parts[i], target, half, best)
                if best == 0.:
                    break
            result[pair] = float(best)
        return result

    def contacts(self, q):
        # A capped positive result is sufficient for the zero-distance query.
        return [pair for pair, distance in self.distances(q, cap=1e-12).items() if distance == 0.]


def sweep(positions, reach, query, starts):
    """Certify every interpolated span using distance's displacement bound.

    The route minimum is enclosed by a lower bound and a sampled distance.
    The distance-reporting resolution has no effect on collision decisions.
    """
    resolution_m = .0001
    max_bound_m = .001
    travel = np.abs(np.diff(positions, axis=0)) @ reach
    refinement = np.maximum(1, 2 ** np.maximum(0, np.frexp(travel / (2 * max_bound_m))[1]))
    largest_bound = float(np.max(travel / (2 * refinement), initial=0.))
    length = np.r_[0., np.cumsum(travel)]
    minimum = {}
    lower = {}
    samples = {}

    def at(tick, q):
        if tick not in samples:
            samples[tick] = {pair: d for pair, d in query(q).items() if d is not None}
            for pair, d in samples[tick].items():
                minimum[pair] = min(minimum.get(pair, np.inf), d)
        return samples[tick]

    def failure(tick, q):
        hits = [pair for pair, d in at(tick, q).items() if d <= 0.]
        if hits:
            segment = max(0, int(np.searchsorted(starts, tick - 1, side="right")) - 1)
            return dict(code="model_collision", segment=segment, tick_ms=max(0., float(tick - 1)), pairs=hits)
        return None

    # Visit each command boundary so a failure maps to the affected edge.
    ends = [*starts, len(positions) - 1]
    for tick in ends:
        rejected = failure(tick, positions[tick])
        if rejected:
            return dict(failure=rejected, largest_between_tick_bound_m=largest_bound)
    for lo, hi in zip(ends, ends[1:]):
        stack = [(lo, hi, positions[lo], positions[hi], length[hi] - length[lo], False)]
        while stack:
            a, b, qa, qb, dist, fractional = stack.pop()
            rejected = failure(a, qa) or failure(b, qb)
            if rejected:
                return dict(failure=rejected, largest_between_tick_bound_m=largest_bound)
            da, db = at(a, qa), at(b, qb)
            bounds = {pair: min(da[pair], db[pair], (da[pair] + db[pair] - dist) / 2)
                      for pair in da}
            refine_tick = b - a <= 1 and dist / 2 >= max_bound_m
            if not refine_tick and all(d > 0. and d >= minimum[pair] - resolution_m
                                       for pair, d in bounds.items()):
                for pair, d in bounds.items():
                    lower[pair] = min(lower.get(pair, np.inf), d)
                continue
            if b - a > 1 and not fractional:
                mid = (a + b) // 2
                q = positions[mid]
                left, right = length[mid] - length[a], length[b] - length[mid]
            else:
                mid = (a + b) / 2
                q = (qa + qb) / 2
                left = right = dist / 2
                fractional = True
                if dist == 0. or np.array_equal(q, qa) or np.array_equal(q, qb):
                    raise ArithmeticError("Cannot resolve continuous clearance at floating-point resolution")
            stack.extend(((mid, b, q, qb, right, fractional), (a, mid, qa, q, left, fractional)))
    return dict(checked_ticks=len(positions) - 1, distance_queries=len(samples),
                largest_between_tick_bound_m=largest_bound, minimum_distances_m=minimum,
                minimum_distance_lower_bounds_m=lower)


def route_clearance(rollout, spec, profile, collision, side, arms, hands):
    from dexstation.control.joint_motion import JointMotion
    from dexstation.control.rollout_preflight import segment_commands

    player = JointMotion(spec, profile)
    player.reset({**{s + "_arm": q for s, q in arms.items()},
                  **{s + "_hand": q for s, q in hands.items()}})
    starts = [segment["start_ms"] for segment in rollout["segments"]]
    for segment in rollout["segments"]:
        for command in segment_commands(segment):
            player.schedule(command, segment["start_ms"] / 1000)
    positions = np.empty((rollout["duration_ms"] + 1, len(arms[side])))
    positions[0] = arms[side]
    for tick in range(rollout["duration_ms"]):
        player.advance_to(tick / 1000, return_commands=False)
        positions[tick + 1] = player.filtered[side + "_arm"]
    return sweep(positions, collision.reach, collision.distances, starts)
