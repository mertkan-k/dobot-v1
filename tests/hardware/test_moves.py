"""Hardware move tests for the Dobot V1.0.

Run them against the real arm (the controller is rebooted before each test)::

    pytest tests/hardware/test_moves.py -m hardware --port COM7 -v -s

Use ``-s`` so the commanded-vs-actual line for each move is visible.
"""

import pytest

from helpers import STEP, format_delta, moved

# name, keyword offsets, the telemetry axis that should respond, expected sign
SINGLE_AXIS = [
    ('up',    {'dz': +STEP}, 'z', +1),
    ('down',  {'dz': -STEP}, 'z', -1),
    ('front', {'dx': +STEP}, 'x', +1),
    ('back',  {'dx': -STEP}, 'x', -1),
    ('left',  {'dy': +STEP}, 'y', +1),
    ('right', {'dy': -STEP}, 'y', -1),
]


def assert_axis_moved(delta, axis, sign, label):
    actual = delta[axis]
    assert moved(delta), (
        f'{label}: arm did not move at all ({format_delta(delta)}). '
        'It may be parked against a travel limit - recentre it by hand and retry.'
    )
    assert actual * sign > 0, (
        f'{label}: {axis} moved {actual:+.2f}, expected the {"+" if sign > 0 else "-"} '
        f'direction ({format_delta(delta)})'
    )
    assert abs(actual) >= STEP / 3, (
        f'{label}: {axis} only moved {actual:+.2f} for a commanded {sign * STEP:+.0f} '
        f'({format_delta(delta)})'
    )


def test_telemetry_is_alive(arm):
    """Sanity check: the arm reports a plausible pose before any move is attempted."""
    pose = arm.settle()
    assert pose is not None
    assert abs(pose['x']) + abs(pose['y']) > 1.0, f'implausible pose: {pose}'


@pytest.mark.parametrize('name, offsets, axis, sign', SINGLE_AXIS,
                         ids=[row[0] for row in SINGLE_AXIS])
def test_single_axis(arm, name, offsets, axis, sign):
    """Each basic direction on its own: left, right, up, down, front, back."""
    _, _, delta = arm.move(**offsets)
    assert_axis_moved(delta, axis, sign, name)


def test_up_then_down(arm):
    """Two opposite moves in sequence should roughly cancel out."""
    _, _, up = arm.move(dz=+STEP)
    assert_axis_moved(up, 'z', +1, 'up')

    _, _, down = arm.move(dz=-STEP)
    assert_axis_moved(down, 'z', -1, 'down')

    net = up['z'] + down['z']
    assert abs(net) < STEP, f'up+down left a net z drift of {net:+.2f}'


def test_left_then_right(arm):
    _, _, left = arm.move(dy=+STEP)
    assert_axis_moved(left, 'y', +1, 'left')

    _, _, right = arm.move(dy=-STEP)
    assert_axis_moved(right, 'y', -1, 'right')

    net = left['y'] + right['y']
    assert abs(net) < STEP, f'left+right left a net y drift of {net:+.2f}'


def test_up_and_left_together(arm):
    """Two axes in a single command frame."""
    _, _, delta = arm.move(dz=+STEP, dy=+STEP)
    assert_axis_moved(delta, 'z', +1, 'up+left (z)')
    assert_axis_moved(delta, 'y', +1, 'up+left (y)')


def test_front_and_up_together(arm):
    """Two axes at once, both in the horizontal/vertical plane."""
    _, _, delta = arm.move(dx=+STEP, dz=+STEP)
    assert_axis_moved(delta, 'x', +1, 'front+up (x)')
    assert_axis_moved(delta, 'z', +1, 'front+up (z)')
