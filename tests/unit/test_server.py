"""HTTP API of the web jog UI, with the controller never started - no serial port."""

import pytest

pytest.importorskip('flask')

from dobot_v1.server import ArmController, create_app  # noqa: E402
from dobot_v1.server.app import main  # noqa: E402
from dobot_v1.server.controller import config_args  # noqa: E402


@pytest.fixture
def client():
    app = create_app(ArmController('NOT-A-PORT'))
    return app.test_client()


def test_index_serves_the_ui(client):
    res = client.get('/')
    assert res.status_code == 200
    assert b'<html' in res.data.lower()


def test_state_reports_disconnected(client):
    state = client.get('/api/state').get_json()
    assert state['connected'] is False
    assert state['telemetry'] is None


@pytest.mark.parametrize('path, body', [
    ('/api/jog', {'axis': 'q', 'delta': 1}),
    ('/api/jog', {'axis': 'x', 'delta': 999}),
    ('/api/jog_start', {'axis': 'x', 'direction': 2}),
    ('/api/goto', {'x': 'nan', 'y': 0}),
    ('/api/gripper', {'action': 'squeeze'}),
    ('/api/config', {'block': 'nope'}),
])
def test_bad_requests_are_rejected(client, path, body):
    assert client.post(path, json=body).status_code == 400


def test_moves_are_refused_until_the_arm_reports(client):
    res = client.post('/api/jog', json={'axis': 'x', 'delta': 5})
    assert res.status_code == 409
    assert 'not connected' in res.get_json()['error']


def test_config_args_validates_percentages():
    with pytest.raises(ValueError, match='percentage'):
        config_args('ratio', {'playback_accel_pct': 0, 'playback_speed_pct': 50,
                              'teach_speed_pct': 50})
    assert config_args('writing', {'acceleration': '12'}) == [12.0]


def test_cli_requires_a_port(monkeypatch):
    monkeypatch.delenv('DOBOT_PORT', raising=False)
    with pytest.raises(SystemExit) as exc:
        main([])
    assert exc.value.code == 2
