"""Role-based waypoint shaping.

Two profiles map one-to-one to the YAML `role` field:

  friendly    -> FriendlyProfile    (direct path, Remote ID on)
  adversarial -> AdversarialProfile (loitering + heading changes, Remote ID off)

Each profile returns a list of (x, y, z) waypoints in ENU meters that
the target_mover will stream to MAVROS as position setpoints. FSS/PX4
handles the actual flight smoothness.
"""

from __future__ import annotations

import math
import random
from abc import ABC, abstractmethod
from typing import List, Tuple

from .scenario_config import DroneSpec


Vec3 = Tuple[float, float, float]


class BehaviorProfile(ABC):
    name: str = 'base'

    @abstractmethod
    def generate_waypoints(
        self,
        spawn: Vec3,
        target: Vec3,
        spec: DroneSpec,
        rng: random.Random,
    ) -> List[Vec3]:
        """Return (x, y, z) waypoints from spawn toward target (ENU meters)."""

    @abstractmethod
    def broadcasts_remote_id(self) -> bool:
        """True if this role simulates a Remote ID beacon."""


def _interp(a: Vec3, b: Vec3, t: float) -> Vec3:
    return (a[0] + (b[0] - a[0]) * t,
            a[1] + (b[1] - a[1]) * t,
            a[2] + (b[2] - a[2]) * t)


def _dist(a: Vec3, b: Vec3) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


class FriendlyProfile(BehaviorProfile):
    """Well-behaved drone: direct path, mild perturbation, Remote ID on."""

    name = 'friendly'

    def broadcasts_remote_id(self) -> bool:
        return True

    def generate_waypoints(
        self,
        spawn: Vec3,
        target: Vec3,
        spec: DroneSpec,
        rng: random.Random,
    ) -> List[Vec3]:
        dist = _dist(spawn, target)
        avg_speed = (spec.speed.min + spec.speed.max) / 2.0
        # Sparse waypoints are fine; PX4 interpolates smoothly between them.
        num_segments = max(2, int(dist / max(avg_speed * 3.0, 1.0)))

        waypoints: List[Vec3] = []
        for i in range(num_segments + 1):
            t = i / num_segments
            x, y, z = _interp(spawn, target, t)
            # Tiny jitter for realism — kept small so PX4 doesn't over-correct.
            x += rng.uniform(-1.0, 1.0)
            y += rng.uniform(-1.0, 1.0)
            z += rng.uniform(-0.5, 0.5)
            z = max(spec.altitude.min, min(spec.altitude.max, z))
            waypoints.append((x, y, z))
        return waypoints


class AdversarialProfile(BehaviorProfile):
    """Bad actor: loitering, heading changes, low altitude, Remote ID off."""

    name = 'adversarial'

    def broadcasts_remote_id(self) -> bool:
        return False

    def generate_waypoints(
        self,
        spawn: Vec3,
        target: Vec3,
        spec: DroneSpec,
        rng: random.Random,
    ) -> List[Vec3]:
        dist = _dist(spawn, target)
        avg_speed = (spec.speed.min + spec.speed.max) / 2.0
        num_segments = max(4, int(dist / max(avg_speed * 3.0, 1.0)))

        base: List[Vec3] = []
        for i in range(num_segments + 1):
            t = i / num_segments
            x, y, z = _interp(spawn, target, t)
            z = rng.uniform(spec.altitude.min, spec.altitude.max)
            base.append((x, y, z))

        waypoints = self._add_loiter(
            base, rng,
            num_loiters=rng.randint(2, 4),
            alt_range=(spec.altitude.min, spec.altitude.max))
        waypoints = self._add_heading_changes(
            waypoints, rng,
            num_changes=rng.randint(1, 3),
            alt_range=(spec.altitude.min, spec.altitude.max))
        return waypoints

    def _add_loiter(
        self,
        base: List[Vec3],
        rng: random.Random,
        num_loiters: int,
        alt_range: Tuple[float, float],
    ) -> List[Vec3]:
        if len(base) < 4:
            return base
        insertion = sorted(
            rng.sample(range(1, len(base) - 1), min(num_loiters, len(base) - 2)))
        result: List[Vec3] = []
        insert_set = set(insertion)

        for i, wp in enumerate(base):
            result.append(wp)
            if i in insert_set:
                radius = rng.uniform(20.0, 80.0)
                loops = rng.randint(1, 2)
                points_per_loop = 8
                center = wp
                for _ in range(loops):
                    for k in range(points_per_loop):
                        angle = 2.0 * math.pi * k / points_per_loop
                        lx = center[0] + radius * math.cos(angle)
                        ly = center[1] + radius * math.sin(angle)
                        lz = rng.uniform(*alt_range)
                        result.append((lx, ly, lz))
        return result

    def _add_heading_changes(
        self,
        waypoints: List[Vec3],
        rng: random.Random,
        num_changes: int,
        alt_range: Tuple[float, float],
    ) -> List[Vec3]:
        if len(waypoints) < 3:
            return waypoints
        indices = sorted(
            rng.sample(range(1, len(waypoints) - 1),
                       min(num_changes, len(waypoints) - 2)))
        result: List[Vec3] = []
        insert_set = set(indices)

        for i, wp in enumerate(waypoints):
            result.append(wp)
            if i in insert_set and i + 1 < len(waypoints):
                nxt = waypoints[i + 1]
                dx, dy = nxt[0] - wp[0], nxt[1] - wp[1]
                heading = math.atan2(dy, dx)
                deviation = rng.choice([-1, 1]) * rng.uniform(math.pi / 6, math.pi / 2)
                new_heading = heading + deviation
                detour_len = rng.uniform(40.0, 120.0)
                detour = (
                    wp[0] + detour_len * math.cos(new_heading),
                    wp[1] + detour_len * math.sin(new_heading),
                    rng.uniform(*alt_range),
                )
                result.append(detour)
        return result


ROLE_TO_PROFILE = {
    'friendly': FriendlyProfile,
    'adversarial': AdversarialProfile,
}


def get_profile(role: str) -> BehaviorProfile:
    if role not in ROLE_TO_PROFILE:
        raise ValueError(
            f'unknown role "{role}", expected one of {sorted(ROLE_TO_PROFILE)}')
    return ROLE_TO_PROFILE[role]()
