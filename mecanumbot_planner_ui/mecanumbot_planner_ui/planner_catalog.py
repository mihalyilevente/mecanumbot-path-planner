"""Planner IDs, harness colours, behavior-tree mapping and Combined weights."""

from __future__ import annotations

import math
import os
from typing import Any, Dict, List

# Our four planners. Colours match mecanumbot_sim_env harness / result pictures.
# NavFn (Nav2's own planner) is left out on purpose: it is not ours. It stays
# in plan_scenarios / drive_scenarios / mecanumbot_eval as the baseline.
PLANNERS: List[Dict[str, str]] = [
    {'id': 'Shortest', 'colour': '#1f77b4'},
    {'id': 'Safest', 'colour': '#2ca02c'},
    {'id': 'Smoothest', 'colour': '#d62728'},
    {'id': 'Combined', 'colour': '#9467bd'},
]

PLANNER_IDS = [entry['id'] for entry in PLANNERS]
COLOURS = {entry['id']: entry['colour'] for entry in PLANNERS}

# The planner whose weights the UI sets, and its weight names. Each weight is a
# planner_server parameter <planner>.<name>_preference in [0, 1].
WEIGHTED_PLANNER = 'Combined'
WEIGHT_NAMES = ('safety', 'smoothness')


def weight_parameter(name: str) -> str:
    """planner_server parameter name of a Combined weight."""
    if name not in WEIGHT_NAMES:
        raise ValueError(f'Unknown weight: {name}')
    return f'{WEIGHTED_PLANNER}.{name}_preference'


def parse_weights(body: Dict[str, Any]) -> Dict[str, float]:
    """Both weights from a request body; ValueError unless each is in [0, 1]."""
    weights = {}
    for name in WEIGHT_NAMES:
        if name not in body:
            raise ValueError(f'{name} is required')
        value = body[name]
        if isinstance(value, bool):
            raise ValueError(f'{name} must be a number')
        try:
            value = float(value)
        except (TypeError, ValueError):
            raise ValueError(f'{name} must be a number') from None
        if not math.isfinite(value) or not 0.0 <= value <= 1.0:
            raise ValueError(f'{name} must be between 0 and 1')
        weights[name] = value
    return weights


def behavior_tree_path(trees_dir: str, planner_id: str) -> str:
    """Absolute path to navigate_to_pose_<planner>.xml for a planner id."""
    if planner_id not in PLANNER_IDS:
        raise ValueError(f'Unknown planner_id: {planner_id}')
    return os.path.join(trees_dir, f'navigate_to_pose_{planner_id.lower()}.xml')


def planner_list() -> List[Dict[str, str]]:
    return [dict(entry) for entry in PLANNERS]
