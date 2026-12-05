"""Flask routes for the planner UI."""

from __future__ import annotations

import os
from typing import Any

from mecanumbot_planner_ui.planner_catalog import parse_weights, planner_list

try:
    from flask import Flask, jsonify, render_template, request
except ImportError:  # pragma: no cover
    Flask = None  # type: ignore[misc, assignment]


def _package_dir() -> str:
    return os.path.dirname(os.path.abspath(__file__))


def create_app(bridge: Any) -> Any:
    if Flask is None:
        raise RuntimeError('Flask is not installed; apt install python3-flask')

    root = _package_dir()
    app = Flask(
        __name__,
        template_folder=os.path.join(root, 'templates'),
        static_folder=os.path.join(root, 'static'),
        static_url_path='/static',
    )

    @app.get('/')
    def index():
        return render_template('index.html')

    @app.get('/api/status')
    def api_status():
        return jsonify(bridge.status())

    @app.get('/api/state')
    def api_state():
        return jsonify(bridge.state(request.args.get('map_version', type=int)))

    @app.get('/api/planners')
    def api_planners():
        return jsonify({'planners': planner_list()})

    @app.get('/api/weights')
    def api_weights():
        result = bridge.get_weights()
        return jsonify(result), 200 if result.get('ok') else 503

    @app.post('/api/weights')
    def api_set_weights():
        try:
            weights = parse_weights(request.get_json(silent=True) or {})
        except ValueError as exc:
            return jsonify({'ok': False, 'error': str(exc)}), 400
        result = bridge.set_weights(weights)
        return jsonify(result), 200 if result.get('ok') else 503

    @app.get('/api/scenarios')
    def api_scenarios():
        # {'scenarios': [...], 'map': running map or None, 'matched': bool}
        return jsonify(bridge.route_sets())

    @app.get('/api/scenarios/<name>')
    def api_scenario_detail(name: str):
        return jsonify(bridge.scenario_detail(name))

    @app.post('/api/select_planner')
    def api_select_planner():
        body = request.get_json(silent=True) or {}
        planner_id = body.get('planner_id')
        if not planner_id:
            return jsonify({'ok': False, 'error': 'planner_id required'}), 400
        return jsonify(bridge.select_planner(planner_id))

    def pose_from_body():
        body = request.get_json(silent=True) or {}
        return float(body['x']), float(body['y']), float(body.get('yaw', 0.0))

    @app.post('/api/goal')
    def api_goal():
        try:
            x, y, yaw = pose_from_body()
        except (KeyError, TypeError, ValueError):
            return jsonify({'ok': False, 'error': 'x, y, yaw required'}), 400
        return jsonify(bridge.set_goal(x, y, yaw))

    @app.post('/api/initial_pose')
    def api_initial_pose():
        try:
            x, y, yaw = pose_from_body()
        except (KeyError, TypeError, ValueError):
            return jsonify({'ok': False, 'error': 'x, y, yaw required'}), 400
        return jsonify(bridge.set_initial_pose(x, y, yaw))

    @app.post('/api/goal/scenario')
    def api_goal_scenario():
        body = request.get_json(silent=True) or {}
        scenario = body.get('scenario')
        pair = body.get('pair')
        if not scenario or not pair:
            return jsonify({'ok': False, 'error': 'scenario and pair required'}), 400
        result = bridge.set_goal_from_scenario(scenario, pair)
        code = 200 if result.get('ok') else 400
        return jsonify(result), code

    @app.post('/api/compare')
    def api_compare():
        return jsonify(bridge.compare())

    @app.post('/api/drive')
    def api_drive():
        return jsonify(bridge.drive())

    @app.post('/api/cancel')
    def api_cancel():
        return jsonify(bridge.cancel())

    return app
