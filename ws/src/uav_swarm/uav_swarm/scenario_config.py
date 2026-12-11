"""Scenario configuration — YAML parsing + validation.

Loads a YAML file into a `ScenarioConfig` dataclass. Each drone carries
a `role` (friendly | adversarial) that selects a behavior profile.
Validation fails fast with a clear ValueError so target_mover never
launches with a malformed config.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import yaml


VALID_ROLES = {'friendly', 'adversarial'}
VALID_ON_FINISH = {'despawn', 'loop', 'hold'}


@dataclass
class Vec3:
    x: float
    y: float
    z: float

    def as_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.z)


@dataclass
class Range:
    min: float
    max: float

    def validate(self, name: str) -> None:
        if self.min > self.max:
            raise ValueError(f'{name}: min ({self.min}) > max ({self.max})')
        if self.min < 0:
            raise ValueError(f'{name}: min ({self.min}) must be >= 0')


@dataclass
class DroneSpec:
    drone_id: str            # must match an FSS namespace, e.g. "uav1"
    role: str                # 'friendly' or 'adversarial'
    speed: Range             # cruise speed range (m/s)
    altitude: Range          # altitude range (m, ENU up)
    on_finish: str = 'hold'  # despawn | loop | hold

    def validate(self) -> None:
        if self.role not in VALID_ROLES:
            raise ValueError(
                f'{self.drone_id}: unknown role "{self.role}", '
                f'expected one of {sorted(VALID_ROLES)}')
        if self.on_finish not in VALID_ON_FINISH:
            raise ValueError(
                f'{self.drone_id}: unknown on_finish "{self.on_finish}", '
                f'expected one of {sorted(VALID_ON_FINISH)}')
        self.speed.validate(f'{self.drone_id}.speed')
        self.altitude.validate(f'{self.drone_id}.altitude')


@dataclass
class SpawnRegion:
    min: Vec3
    max: Vec3

    def validate(self) -> None:
        for axis in ('x', 'y', 'z'):
            lo = getattr(self.min, axis)
            hi = getattr(self.max, axis)
            if lo > hi:
                raise ValueError(
                    f'spawn_region.{axis}: min ({lo}) > max ({hi})')


@dataclass
class ScenarioConfig:
    name: str
    world_name: str
    target: Vec3
    spawn_region: SpawnRegion
    sim_tick_rate: float
    drones: List[DroneSpec] = field(default_factory=list)
    random_seed: Optional[int] = None
    waypoint_tolerance: float = 1.0   # metres (scaled up from square-path 0.3)

    @classmethod
    def load_from_yaml(cls, path: str | Path) -> 'ScenarioConfig':
        path = Path(path)
        if not path.exists():
            raise ValueError(f'config file not found: {path}')
        with path.open('r') as f:
            raw = yaml.safe_load(f)
        if not raw or 'scenario' not in raw:
            raise ValueError(f'{path}: missing top-level "scenario" key')
        s = raw['scenario']

        try:
            target = Vec3(**s['target'])
            region = SpawnRegion(
                min=Vec3(**s['spawn_region']['min']),
                max=Vec3(**s['spawn_region']['max']))
            drones = [
                DroneSpec(
                    drone_id=d['id'],
                    role=d['role'],
                    speed=Range(**d['speed']),
                    altitude=Range(**d['altitude']),
                    on_finish=d.get('on_finish', 'hold'),
                )
                for d in s.get('drones', [])
            ]
        except (KeyError, TypeError) as e:
            raise ValueError(f'{path}: malformed YAML structure: {e}') from e

        cfg = cls(
            name=s.get('name', 'unnamed'),
            world_name=s.get('world_name', 'arpo'),
            target=target,
            spawn_region=region,
            sim_tick_rate=float(s.get('sim_tick_rate', 20.0)),
            drones=drones,
            random_seed=s.get('random_seed'),
            waypoint_tolerance=float(s.get('waypoint_tolerance', 1.0)),
        )
        cfg.validate()
        return cfg

    def find_drone(self, drone_id: str) -> DroneSpec:
        for d in self.drones:
            if d.drone_id == drone_id:
                return d
        raise ValueError(
            f'drone_id "{drone_id}" not in scenario; '
            f'known ids: {[d.drone_id for d in self.drones]}')

    def validate(self) -> None:
        if not self.drones:
            raise ValueError('scenario has zero drones')

        ids = [d.drone_id for d in self.drones]
        duplicates = {i for i in ids if ids.count(i) > 1}
        if duplicates:
            raise ValueError(f'duplicate drone ids: {sorted(duplicates)}')

        if self.sim_tick_rate <= 0:
            raise ValueError(f'sim_tick_rate must be > 0, got {self.sim_tick_rate}')

        if self.waypoint_tolerance <= 0:
            raise ValueError(
                f'waypoint_tolerance must be > 0, got {self.waypoint_tolerance}')

        self.spawn_region.validate()
        for drone in self.drones:
            drone.validate()
