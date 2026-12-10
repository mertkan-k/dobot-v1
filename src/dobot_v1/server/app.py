"""Web jog UI for the Dobot V1.0.

Run it with the ``dobot-server`` command (installed with the ``server`` extra)::

    dobot-server --port COM7            # Windows
    dobot-server --port /dev/ttyUSB0    # Linux

or embed it: ``create_app(ArmController(port))`` returns a Flask app, and the caller
decides when to ``start()`` and ``stop()`` the controller.
"""

from __future__ import annotations

import argparse
import logging
import math
import os

from flask import Blueprint, Flask, current_app, jsonify, request

from .controller import (
    AXES,
    CONFIG_BLOCKS,
    GRIPPER_ACTIONS,
    JOG_SPEED,
    MAX_STEP,
    ArmController,
    config_args,
)

DEFAULT_HOST = '127.0.0.1'
DEFAULT_HTTP_PORT = 5000


bp = Blueprint('dobot', __name__, static_folder='static')


def _controller() -> ArmController:
    return current_app.extensions['dobot_controller']


@bp.get('/')
def index():
    return bp.send_static_file('index.html')


@bp.get('/api/state')
def get_state():
    return jsonify(_controller().snapshot())


@bp.post('/api/jog')
def post_jog():
    data = request.get_json(silent=True) or {}
    axis = data.get('axis')
    if axis not in AXES:
        return jsonify(error=f'unknown axis: {axis!r}'), 400
    try:
        delta = float(data.get('delta'))
    except (TypeError, ValueError):
        return jsonify(error='delta must be a number'), 400
    if not math.isfinite(delta) or abs(delta) > MAX_STEP:
        return jsonify(error=f'delta must be finite and at most {MAX_STEP}'), 400
    try:
        return jsonify(_controller().jog(axis, delta))
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/jog_start')
def post_jog_start():
    data = request.get_json(silent=True) or {}
    axis = data.get('axis')
    if axis not in AXES:
        return jsonify(error=f'unknown axis: {axis!r}'), 400
    try:
        direction = int(data.get('direction'))
    except (TypeError, ValueError):
        return jsonify(error='direction must be 1 or -1'), 400
    if direction not in (1, -1):
        return jsonify(error='direction must be 1 or -1'), 400
    try:
        speed = float(data.get('speed', JOG_SPEED))
    except (TypeError, ValueError):
        return jsonify(error='speed must be a number'), 400
    if not math.isfinite(speed) or not 1.0 <= speed <= 100.0:
        return jsonify(error='speed must be between 1 and 100'), 400
    # Joint mode drives one joint at a time, which is how the joint limits get measured.
    linear = not bool(data.get('joint', False))
    try:
        return jsonify(_controller().start_jog(axis, direction, speed, linear=linear))
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/jog_stop')
def post_jog_stop():
    return jsonify(_controller().stop_jog())


@bp.post('/api/sync')
def post_sync():
    try:
        return jsonify(_controller().sync_target_to_arm())
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/goto')
def post_goto():
    data = request.get_json(silent=True) or {}
    try:
        x, y = float(data.get('x')), float(data.get('y'))
    except (TypeError, ValueError):
        return jsonify(error='x and y must be numbers'), 400
    if not (math.isfinite(x) and math.isfinite(y)):
        return jsonify(error='x and y must be finite'), 400
    try:
        return jsonify(_controller().goto(x, y, append=bool(data.get('append'))))
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/path_clear')
def post_path_clear():
    return jsonify(_controller().clear_path())


@bp.post('/api/gripper')
def post_gripper():
    data = request.get_json(silent=True) or {}
    action = data.get('action')
    if action not in GRIPPER_ACTIONS:
        return jsonify(error=f'unknown gripper action: {action!r}'), 400
    try:
        return jsonify(_controller().gripper(action))
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/motion')
def post_motion():
    data = request.get_json(silent=True) or {}
    return jsonify(_controller().set_motion_enabled(data.get('enabled', False)))


@bp.post('/api/wrist')
def post_wrist():
    data = request.get_json(silent=True) or {}
    return jsonify(_controller().set_hold_wrist(data.get('hold', True)))


@bp.post('/api/config')
def post_config():
    data = request.get_json(silent=True) or {}
    block = data.get('block')
    if block not in CONFIG_BLOCKS:
        return jsonify(error=f'unknown config block: {block!r}'), 400
    try:
        args = config_args(block, data.get('values') or {})
    except ValueError as exc:
        return jsonify(error=str(exc)), 400
    try:
        return jsonify(_controller().configure(block, args))
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@bp.post('/api/reset')
def post_reset():
    return jsonify(_controller().request_reset())


def create_app(controller: ArmController) -> Flask:
    """Build the Flask app around an (unstarted) controller."""
    app = Flask(__name__, static_folder=None)
    app.extensions['dobot_controller'] = controller
    app.register_blueprint(bp)
    return app


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        prog='dobot-server', description='Web jog UI for the Dobot V1.0 robot arm.')
    parser.add_argument(
        '--port', default=os.environ.get('DOBOT_PORT'),
        help='serial port of the arm, e.g. COM7 or /dev/ttyUSB0 (default: $DOBOT_PORT)')
    parser.add_argument('--host', default=DEFAULT_HOST,
                        help=f'HTTP bind address (default {DEFAULT_HOST})')
    parser.add_argument('--http-port', type=int, default=DEFAULT_HTTP_PORT,
                        help=f'HTTP port (default {DEFAULT_HTTP_PORT})')
    args = parser.parse_args(argv)
    if not args.port:
        parser.error('no serial port given - pass --port or set DOBOT_PORT')

    logging.basicConfig(level=logging.INFO)
    # ~4 polls a second of access logging buries the arm's own warnings.
    logging.getLogger('werkzeug').setLevel(logging.WARNING)
    controller = ArmController(args.port)
    app = create_app(controller)
    controller.start()
    try:
        app.run(host=args.host, port=args.http_port, threaded=True, use_reloader=False)
    finally:
        controller.stop()


if __name__ == '__main__':
    main()
