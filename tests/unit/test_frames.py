"""Frame-layout checks for the command builders.

Pure byte-level tests against the V1 protocol spec - no hardware, no serial port. They
exist because several payload slots are easy to get subtly wrong: the additive modes
order the offsets Y, X, Z while the target modes use X, Y, Z, and the config frames pack
their parameters two slots in.
"""

import struct

import pytest

import dobot_v1


def frame(values):
    """Encode like DobotV1.send does, then decode back to the 10 payload floats."""
    payload = [float(v) for v in values] + [0.0] * (dobot_v1.PAYLOAD_FLOATS - len(values))
    raw = (bytes([dobot_v1.HEADER])
           + struct.pack(dobot_v1.PAYLOAD_FORMAT, *payload)
           + bytes([dobot_v1.FOOTER]))
    assert len(raw) == dobot_v1.FRAME_LEN
    assert raw[0] == dobot_v1.HEADER and raw[-1] == dobot_v1.FOOTER
    return list(struct.unpack(dobot_v1.PAYLOAD_FORMAT, raw[1:-1]))


def test_target_moves_order_offsets_x_y_z():
    assert frame(dobot_v1.build_move_to(10, 20, 30, r=40, gripper=90, pause=1.5)) == [
        3, 0, 10, 20, 30, 40, 0, dobot_v1.MOVE_MOVL, 90, 1.5]
    assert frame(dobot_v1.build_move_to_joint(10, 20, 30, mode=dobot_v1.MOVE_JUMP)) == [
        6, 0, 10, 20, 30, 0, 0, dobot_v1.MOVE_JUMP, 0, 0]


def test_additive_moves_order_offsets_y_x_z():
    assert frame(dobot_v1.build_relative_move(dx=1, dy=2, dz=3, r=4, suction=True)) == [
        1, 0, 2, 1, 3, 4, 1, 0, 0, 0]
    assert frame(dobot_v1.build_trace_move(dx=1, dy=2, dz=3, start_vel=10, end_vel=20,
                                           max_vel=30)) == [
        4, 0, 2, 1, 3, 0, 0, 10, 20, 30]


def test_config_frames_carry_mode_then_parameters():
    assert frame(dobot_v1.build_playback_config(1, 2, 3, 4, 5, 6, pause=7,
                                                jump_height=8)) == [
        9, dobot_v1.CONFIG_PLAYBACK, 1, 2, 3, 4, 5, 6, 7, 8]
    assert frame(dobot_v1.build_end_effector(dobot_v1.EFFECTOR_GRIPPER)) == [
        9, dobot_v1.CONFIG_END_EFFECTOR, 1, 0, 0, 0, 0, 0, 0, 0]
    assert frame(dobot_v1.build_initial_angles(45, -30)) == [
        9, dobot_v1.CONFIG_INITIAL_ANGLES, 45, -30, 0, 0, 0, 0, 0, 0]
    assert frame(dobot_v1.build_speed_ratio(50, 60, 70)) == [
        10, 0, 50, 60, 70, 0, 0, 0, 0, 0]


def test_config_rejects_more_parameters_than_the_frame_holds():
    with pytest.raises(ValueError):
        dobot_v1.build_config(dobot_v1.CONFIG_TEACH, *range(9))


def test_jog_frame_selects_state_by_jog_kind():
    assert frame(dobot_v1.build_jog(dobot_v1.JOG_Z_POS, speed=75)) == [
        7, 5, 0, 0, 0, 0, 0, 75, 0, 0]
    assert frame(dobot_v1.build_jog(dobot_v1.JOG_RELEASE, linear=False)) == [
        2, 0, 0, 0, 0, 0, 0, 50, 0, 0]
