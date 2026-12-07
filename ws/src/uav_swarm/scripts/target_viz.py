#!/usr/bin/env python3
"""target_viz — offline 3D plot of scenario paths.

Reads a scenario YAML, picks random spawns + generates role-shaped waypoints,
and plots them in 3D with matplotlib. No ROS / Gazebo needed — use this to
sanity-check that friendly paths look direct and adversarial paths look erratic
BEFORE launching a full scenario in Gazebo.

Usage:
    ros2 run uav_swarm target_viz --config /path/to/scenario.yaml --out /tmp/paths.png
"""

from __future__ import annotations

import argparse
import random
import sys

try:
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (registers 3d projection)
except ImportError:
    plt = None

from uav_swarm.behavior_profiles import get_profile
from uav_swarm.path_generator import PathGenerator
from uav_swarm.scenario_config import ScenarioConfig


def visualize(config_path: str, out_path: str | None, show: bool) -> int:
    if plt is None:
        print('matplotlib not installed: apt install python3-matplotlib', file=sys.stderr)
        return 2

    config = ScenarioConfig.load_from_yaml(config_path)
    target = config.target.as_tuple()
    bmin = config.spawn_region.min.as_tuple()
    bmax = config.spawn_region.max.as_tuple()

    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')

    for i, spec in enumerate(config.drones):
        rng = random.Random(
            (config.random_seed + i) if config.random_seed is not None else None)
        spawn = PathGenerator.random_spawn(
            bmin, bmax, spec.altitude.min, spec.altitude.max, rng)
        waypoints = PathGenerator.generate(
            spawn, target, get_profile(spec.role), spec, rng)

        xs = [wp[0] for wp in waypoints]
        ys = [wp[1] for wp in waypoints]
        zs = [wp[2] for wp in waypoints]

        color = 'tab:blue' if spec.role == 'friendly' else 'tab:red'
        ax.plot(xs, ys, zs, color=color, alpha=0.7, linewidth=1.0,
                label=f'{spec.drone_id} ({spec.role})')
        ax.scatter([xs[0]], [ys[0]], [zs[0]], color=color, s=40, marker='o')

    ax.scatter([target[0]], [target[1]], [target[2]],
               s=250, c='tab:green', marker='*', label='Target')

    ax.set_xlabel('East (m)')
    ax.set_ylabel('North (m)')
    ax.set_zlabel('Up (m)')
    ax.set_title(f'Scenario: {config.name} ({len(config.drones)} drones)')
    ax.legend(loc='upper right', fontsize='small')

    if out_path:
        fig.tight_layout()
        fig.savefig(out_path, dpi=150)
        print(f'wrote {out_path}')
    if show:
        plt.show()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='scenario YAML path')
    parser.add_argument('--out', default=None, help='output PNG path')
    parser.add_argument('--show', action='store_true', help='open matplotlib window')
    args = parser.parse_args()
    return visualize(args.config, args.out, args.show)


if __name__ == '__main__':
    raise SystemExit(main())
