import os

import pytest

from mecanumbot_planner_ui.planner_catalog import (
    PLANNER_IDS,
    behavior_tree_path,
    parse_weights,
    planner_list,
    weight_parameter,
)


def test_planner_list_has_our_four_without_navfn():
    entries = planner_list()
    assert [e['id'] for e in entries] == PLANNER_IDS
    assert PLANNER_IDS == ['Shortest', 'Safest', 'Smoothest', 'Combined']


def test_behavior_tree_path():
    path = behavior_tree_path('/trees', 'Safest')
    assert path == os.path.join('/trees', 'navigate_to_pose_safest.xml')
    with pytest.raises(ValueError):
        behavior_tree_path('/trees', 'NavFn')


def test_weight_parameter_names():
    assert weight_parameter('safety') == 'Combined.safety_preference'
    assert weight_parameter('smoothness') == 'Combined.smoothness_preference'
    with pytest.raises(ValueError):
        weight_parameter('length')


def test_parse_weights():
    assert parse_weights({'safety': 0.25, 'smoothness': 1}) == {
        'safety': 0.25, 'smoothness': 1.0}
    assert parse_weights({'safety': '0', 'smoothness': '0.5'}) == {
        'safety': 0.0, 'smoothness': 0.5}
    for bad in (
        {'safety': 0.5},
        {'safety': 1.5, 'smoothness': 0.5},
        {'safety': -0.1, 'smoothness': 0.5},
        {'safety': float('nan'), 'smoothness': 0.5},
        {'safety': 'a lot', 'smoothness': 0.5},
        {'safety': None, 'smoothness': 0.5},
        {'safety': True, 'smoothness': 0.5},
    ):
        with pytest.raises(ValueError):
            parse_weights(bad)
