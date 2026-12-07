"""Pure-function waypoint generator.

Given a spawn position, target, behavior profile, and drone spec, returns
the list of (x, y, z) waypoints the target_mover streams to MAVROS.
No ROS dependency — can be exercised standalone with pytest.
"""

from __future__ import annotations

import random
from typing import List, Tuple

from .behavior_profiles import BehaviorProfile
from .scenario_config import DroneSpec


Vec3 = Tuple[float, float, float]


class PathGenerator:

    @staticmethod
    def generate(
        spawn: Vec3,
        target: Vec3,
        profile: BehaviorProfile,
        spec: DroneSpec,
        rng: random.Random | None = None,
    ) -> List[Vec3]:
        """Return waypoints from spawn to target shaped by `profile`.

        The last waypoint is always `target` so callers can treat arrival
        as an exact equality on the final index.
        """
        if rng is None:
            rng = random.Random()
        waypoints = profile.generate_waypoints(spawn, target, spec, rng)
        if not waypoints or waypoints[-1] != target:
            waypoints.append(target)
        return waypoints

    @staticmethod
    def random_spawn(
        bounds_min: Vec3,
        bounds_max: Vec3,
        altitude_min: float,
        altitude_max: float,
        rng: random.Random,
    ) -> Vec3:
        """Pick a random point inside `spawn_region`, altitude clamped to drone spec."""
        alt_lo = max(bounds_min[2], altitude_min)
        alt_hi = min(bounds_max[2], altitude_max)
        if alt_lo > alt_hi:
            alt_lo, alt_hi = bounds_min[2], bounds_max[2]
        return (
            rng.uniform(bounds_min[0], bounds_max[0]),
            rng.uniform(bounds_min[1], bounds_max[1]),
            rng.uniform(alt_lo, alt_hi),
        )
