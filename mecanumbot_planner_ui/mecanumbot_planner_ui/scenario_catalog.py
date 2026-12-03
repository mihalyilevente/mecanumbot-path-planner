"""Load start/goal scenario YAML files (no rclpy)."""

from __future__ import annotations

import os
from typing import Any, Dict, List, Optional

import yaml


def list_scenarios(scenarios_dir: str) -> List[str]:
    """Return scenario basenames (without .yaml), sorted."""
    if not scenarios_dir or not os.path.isdir(scenarios_dir):
        return []
    names = []
    for entry in os.listdir(scenarios_dir):
        if entry.endswith('.yaml'):
            names.append(entry[:-5])
    return sorted(names)


def scenario_path(scenarios_dir: str, name: str) -> str:
    if name.endswith('.yaml'):
        name = name[:-5]
    if os.path.sep in name or (os.path.altsep and os.path.altsep in name):
        raise ValueError('Scenario name must be a bare basename')
    path = os.path.join(scenarios_dir, name + '.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'Scenario not found: {name}')
    return path


def load_scenario(scenarios_dir: str, name: str) -> Dict[str, Any]:
    path = scenario_path(scenarios_dir, name)
    with open(path, encoding='utf-8') as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or 'pairs' not in data:
        raise ValueError(f'Invalid scenario file: {name}')
    return data


def find_pair(scenario: Dict[str, Any], pair_name: str) -> Optional[Dict[str, Any]]:
    for pair in scenario.get('pairs', []):
        if pair.get('name') == pair_name:
            return pair
    return None


def map_name_from_yaml(yaml_filename: str) -> Optional[str]:
    """Map name from map_server's yaml_filename: the file name without .yaml."""
    name = os.path.basename((yaml_filename or '').strip())
    if name.endswith('.yaml'):
        name = name[:-5]
    return name or None


def _map_of(scenarios_dir: str, name: str) -> Optional[str]:
    """The map a route set was made for: its `map` field, else its file name."""
    try:
        return str(load_scenario(scenarios_dir, name).get('map') or name)
    except (OSError, ValueError, yaml.YAMLError):
        return None


def route_sets_for_map(scenarios_dir: str, map_name: Optional[str]) -> Dict[str, Any]:
    """Route sets to offer while `map_name` is running.

    If route sets were made for the running map, only those are offered, so a
    set for another room cannot be picked by mistake. If the map is unknown, or
    no set was made for it, every set is offered and `matched` is False.
    """
    names = list_scenarios(scenarios_dir)
    matching = [n for n in names if map_name and _map_of(scenarios_dir, n) == map_name]
    return {
        'scenarios': matching or names,
        'map': map_name,
        'matched': bool(matching),
    }
