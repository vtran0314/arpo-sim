"""Unit tests for PathGenerator and role-based profiles — no ROS2."""

import random

import pytest

from uav_swarm.behavior_profiles import (
    AdversarialProfile,
    FriendlyProfile,
    ROLE_TO_PROFILE,
    get_profile,
)
from uav_swarm.path_generator import PathGenerator
from uav_swarm.scenario_config import DroneSpec, Range


def _spec(role='friendly', alt_min=30.0, alt_max=60.0):
    return DroneSpec(
        drone_id='uav1',
        role=role,
        speed=Range(2.0, 4.0),
        altitude=Range(alt_min, alt_max),
    )


def test_friendly_last_waypoint_is_target():
    spawn = (200.0, 100.0, 50.0)
    target = (0.0, 0.0, 30.0)
    rng = random.Random(0)
    wps = PathGenerator.generate(spawn, target, FriendlyProfile(), _spec(), rng)
    assert wps[-1] == target


def test_adversarial_last_waypoint_is_target():
    spawn = (200.0, 100.0, 20.0)
    target = (0.0, 0.0, 30.0)
    rng = random.Random(0)
    spec = _spec(role='adversarial', alt_min=15.0, alt_max=35.0)
    wps = PathGenerator.generate(spawn, target, AdversarialProfile(), spec, rng)
    assert wps[-1] == target


def test_friendly_path_has_reasonable_length():
    spawn = (200.0, 0.0, 50.0)
    target = (0.0, 0.0, 50.0)   # 200 m horizontal
    rng = random.Random(0)
    wps = PathGenerator.generate(spawn, target, FriendlyProfile(), _spec(), rng)
    # avg_speed 3 m/s, segment every 9 m (speed*3); 200/9 ≈ 22 waypoints + target.
    assert 5 < len(wps) < 50


def test_adversarial_longer_than_friendly():
    spawn = (200.0, 0.0, 20.0)
    target = (0.0, 0.0, 30.0)
    spec = _spec(role='adversarial', alt_min=15.0, alt_max=35.0)
    rng_a = random.Random(42)
    rng_f = random.Random(42)
    adv = PathGenerator.generate(spawn, target, AdversarialProfile(), spec, rng_a)
    friendly = PathGenerator.generate(spawn, target, FriendlyProfile(), _spec(), rng_f)
    assert len(adv) > len(friendly) * 1.2


def test_remote_id_flags():
    assert FriendlyProfile().broadcasts_remote_id() is True
    assert AdversarialProfile().broadcasts_remote_id() is False


def test_friendly_altitude_clamped():
    spawn = (200.0, 0.0, 50.0)
    target = (0.0, 0.0, 50.0)
    rng = random.Random(0)
    spec = _spec(alt_min=30.0, alt_max=60.0)
    wps = PathGenerator.generate(spawn, target, FriendlyProfile(), spec, rng)
    for wp in wps[:-1]:  # last wp is target, not clamped
        assert 30.0 <= wp[2] <= 60.0


def test_seeded_rng_is_reproducible():
    spawn = (100.0, 100.0, 50.0)
    target = (0.0, 0.0, 30.0)
    spec = _spec()
    a = PathGenerator.generate(spawn, target, FriendlyProfile(), spec, random.Random(1))
    b = PathGenerator.generate(spawn, target, FriendlyProfile(), spec, random.Random(1))
    assert a == b


def test_random_spawn_within_bounds():
    bmin, bmax = (-100.0, -100.0, 20.0), (100.0, 100.0, 80.0)
    rng = random.Random(7)
    for _ in range(20):
        s = PathGenerator.random_spawn(bmin, bmax, 30.0, 60.0, rng)
        assert bmin[0] <= s[0] <= bmax[0]
        assert bmin[1] <= s[1] <= bmax[1]
        assert 30.0 <= s[2] <= 60.0


def test_get_profile_mapping():
    assert isinstance(get_profile('friendly'), FriendlyProfile)
    assert isinstance(get_profile('adversarial'), AdversarialProfile)


def test_get_profile_rejects_unknown():
    with pytest.raises(ValueError, match='unknown role'):
        get_profile('exotic')


def test_role_registry_contains_both():
    assert set(ROLE_TO_PROFILE.keys()) == {'friendly', 'adversarial'}
