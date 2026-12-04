import os
import textwrap

from mecanumbot_planner_ui.scenario_catalog import (
    find_pair,
    list_scenarios,
    load_scenario,
    map_name_from_yaml,
    route_sets_for_map,
)


def _write_set(directory, file_name, map_name):
    (directory / f'{file_name}.yaml').write_text(
        f'map: {map_name}\npairs:\n  - name: p\n    start: [0, 0, 0]\n    goal: [1, 0, 0]\n',
        encoding='utf-8')


def test_map_name_from_yaml():
    path = '/ws/install/share/maps/test_slalom/test_slalom.yaml'
    assert map_name_from_yaml(path) == 'test_slalom'
    assert map_name_from_yaml('AI_dept') == 'AI_dept'
    assert map_name_from_yaml('') is None
    assert map_name_from_yaml(None) is None


def test_route_sets_only_for_running_map(tmp_path):
    _write_set(tmp_path, 'room_a', 'room_a')
    _write_set(tmp_path, 'room_b', 'room_b')
    # The map field decides, not the file name.
    _write_set(tmp_path, 'room_a_extra', 'room_a')
    routes = route_sets_for_map(str(tmp_path), 'room_a')
    assert routes == {'scenarios': ['room_a', 'room_a_extra'], 'map': 'room_a', 'matched': True}


def test_route_sets_fall_back_to_all(tmp_path):
    _write_set(tmp_path, 'room_a', 'room_a')
    _write_set(tmp_path, 'room_b', 'room_b')
    (tmp_path / 'broken.yaml').write_text('not: [a, scenario', encoding='utf-8')
    everything = ['broken', 'room_a', 'room_b']
    unknown = route_sets_for_map(str(tmp_path), None)
    assert unknown == {'scenarios': everything, 'map': None, 'matched': False}
    no_set = route_sets_for_map(str(tmp_path), 'my_own_map')
    assert no_set == {'scenarios': everything, 'map': 'my_own_map', 'matched': False}


def test_list_and_load(tmp_path):
    content = textwrap.dedent(
        """\
        map: demo
        pairs:
          - name: a_to_b
            start: [0.0, 0.0, 0.0]
            goal: [1.0, 0.0, 0.0]
        """
    )
    (tmp_path / 'demo.yaml').write_text(content, encoding='utf-8')
    assert list_scenarios(str(tmp_path)) == ['demo']
    data = load_scenario(str(tmp_path), 'demo')
    assert data['map'] == 'demo'
    pair = find_pair(data, 'a_to_b')
    assert pair['goal'] == [1.0, 0.0, 0.0]


def test_repo_gap_scenario_if_present():
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
    scenarios = os.path.join(root, 'mecanumbot_sim_env', 'scenarios')
    if not os.path.isdir(scenarios):
        return
    names = list_scenarios(scenarios)
    assert 'test_gap_vs_detour' in names
    data = load_scenario(scenarios, 'test_gap_vs_detour')
    assert find_pair(data, 'through_or_around') is not None
