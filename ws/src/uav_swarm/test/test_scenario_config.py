"""Unit tests for scenario_config — no ROS2 / Gazebo required."""

from pathlib import Path

import pytest
import yaml

from uav_swarm.scenario_config import ScenarioConfig


FIXTURES = Path(__file__).parent / 'fixtures'
FIXTURES.mkdir(exist_ok=True)


def _write(name: str, data: dict) -> Path:
    path = FIXTURES / name
    path.write_text(yaml.safe_dump(data))
    return path


def _minimal_drone(**overrides) -> dict:
    d = {
        'id': 'uav1',
        'role': 'friendly',
        'speed': {'min': 2.0, 'max': 4.0},
        'altitude': {'min': 30.0, 'max': 60.0},
    }
    d.update(overrides)
    return d


def _minimal_scenario(drones=None) -> dict:
    return {
        'scenario': {
            'name': 'test',
            'world_name': 'arpo',
            'target': {'x': 0.0, 'y': 0.0, 'z': 30.0},
            'spawn_region': {
                'min': {'x': -100.0, 'y': -100.0, 'z': 20.0},
                'max': {'x': 100.0, 'y': 100.0, 'z': 80.0},
            },
            'sim_tick_rate': 20.0,
            'drones': drones or [_minimal_drone()],
        }
    }


def test_loads_valid_config():
    p = _write('valid.yaml', _minimal_scenario())
    cfg = ScenarioConfig.load_from_yaml(p)
    assert cfg.name == 'test'
    assert cfg.world_name == 'arpo'
    assert len(cfg.drones) == 1
    assert cfg.drones[0].drone_id == 'uav1'
    assert cfg.drones[0].role == 'friendly'


def test_find_drone_returns_match():
    p = _write('find.yaml', _minimal_scenario(
        [_minimal_drone(id='uav1'), _minimal_drone(id='uav2', role='adversarial')]))
    cfg = ScenarioConfig.load_from_yaml(p)
    assert cfg.find_drone('uav2').role == 'adversarial'


def test_find_drone_raises_on_missing():
    p = _write('missing.yaml', _minimal_scenario())
    cfg = ScenarioConfig.load_from_yaml(p)
    with pytest.raises(ValueError, match='not in scenario'):
        cfg.find_drone('uav99')


def test_rejects_missing_file():
    with pytest.raises(ValueError, match='not found'):
        ScenarioConfig.load_from_yaml('/does/not/exist.yaml')


def test_rejects_duplicate_ids():
    drones = [_minimal_drone(id='uav1'), _minimal_drone(id='uav1')]
    p = _write('dup.yaml', _minimal_scenario(drones))
    with pytest.raises(ValueError, match='duplicate'):
        ScenarioConfig.load_from_yaml(p)


def test_rejects_unknown_role():
    drones = [_minimal_drone(role='exotic')]
    p = _write('bad_role.yaml', _minimal_scenario(drones))
    with pytest.raises(ValueError, match='unknown role'):
        ScenarioConfig.load_from_yaml(p)


def test_rejects_inverted_speed_range():
    drones = [_minimal_drone(speed={'min': 10.0, 'max': 1.0})]
    p = _write('bad_speed.yaml', _minimal_scenario(drones))
    with pytest.raises(ValueError, match='speed'):
        ScenarioConfig.load_from_yaml(p)


def test_rejects_negative_tick_rate():
    data = _minimal_scenario()
    data['scenario']['sim_tick_rate'] = -1.0
    p = _write('bad_rate.yaml', data)
    with pytest.raises(ValueError, match='sim_tick_rate'):
        ScenarioConfig.load_from_yaml(p)


def test_rejects_empty_drones():
    data = _minimal_scenario()
    data['scenario']['drones'] = []
    p = _write('empty.yaml', data)
    with pytest.raises(ValueError, match='zero drones'):
        ScenarioConfig.load_from_yaml(p)
