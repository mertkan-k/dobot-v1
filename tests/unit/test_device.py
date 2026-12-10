"""DobotV1 and the frame parser, driven through a fake serial port - no hardware."""

import math
import struct

import pytest
import serial

import dobot_v1
from dobot_v1.protocol import _take_frame

POSE = (200.0, 10.0, 30.0, 5.0, 1.0, 20.0, 40.0, 0.0, 0.0, 0.0)


def telemetry_frame(values=POSE):
    return dobot_v1.encode_frame(values)


class FakeSerial:
    """Just enough of serial.Serial for DobotV1; records how the port was opened."""

    instances = []

    def __init__(self):
        self.port = None
        self.baudrate = None
        self.timeout = None
        self.dtr = True
        self.rts = True
        self.opened_with = None
        self.incoming = bytearray()
        self.written = bytearray()
        self.closed = False
        FakeSerial.instances.append(self)

    def open(self):
        self.opened_with = {'dtr': self.dtr, 'rts': self.rts}

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, n):
        chunk = bytes(self.incoming[:n])
        del self.incoming[:n]
        return chunk

    def reset_input_buffer(self):
        self.incoming.clear()

    def write(self, data):
        self.written.extend(data)

    def flush(self):
        pass

    def close(self):
        self.closed = True


@pytest.fixture
def fake_port(monkeypatch):
    FakeSerial.instances.clear()
    monkeypatch.setattr(serial, 'Serial', FakeSerial)
    monkeypatch.setattr(dobot_v1.device.time, 'sleep', lambda s: None)
    return FakeSerial.instances


def test_connect_keeps_dtr_and_rts_low_so_the_mega_does_not_reboot(fake_port):
    with dobot_v1.DobotV1('COM9') as arm:
        port = fake_port[0]
        assert port.opened_with == {'dtr': False, 'rts': False}
        assert port.baudrate == dobot_v1.BAUD_RATE
    assert arm.ser.closed


def test_reset_pulses_dtr_then_releases_it(fake_port):
    dobot_v1.DobotV1('COM9', reset=True)
    port = fake_port[0]
    assert port.opened_with == {'dtr': True, 'rts': True}
    assert (port.dtr, port.rts) == (False, False)


def test_status_decodes_a_frame_split_across_reads_and_noise(fake_port):
    arm = dobot_v1.DobotV1('COM9')
    arm.ser.incoming += b'\x00\x5a\xa5' + telemetry_frame()
    status = arm.status(timeout=1.0)
    assert list(status) == list(dobot_v1.STATUS_FIELDS)
    assert status['x'] == pytest.approx(200.0)
    assert status['fore_arm'] == pytest.approx(40.0)


def test_status_raises_pose_fault_when_every_frame_is_nan(fake_port):
    arm = dobot_v1.DobotV1('COM9')
    arm.ser.incoming += telemetry_frame([math.nan] * 10) * 3
    with pytest.raises(dobot_v1.PoseFault):
        arm.status(timeout=0.2)


def test_status_times_out_when_the_arm_is_silent(fake_port):
    arm = dobot_v1.DobotV1('COM9')
    with pytest.raises(TimeoutError, match='COM9'):
        arm.status(timeout=0.1)


def test_send_writes_one_padded_frame(fake_port):
    arm = dobot_v1.DobotV1('COM9')
    arm.send([3, 0, 1.5])
    raw = bytes(arm.ser.written)
    assert len(raw) == dobot_v1.FRAME_LEN
    assert raw[0] == dobot_v1.HEADER and raw[-1] == dobot_v1.FOOTER
    assert struct.unpack(dobot_v1.PAYLOAD_FORMAT, raw[1:-1]) == (3, 0, 1.5, 0, 0, 0, 0, 0, 0, 0)


def test_send_rejects_oversized_payloads(fake_port):
    arm = dobot_v1.DobotV1('COM9')
    with pytest.raises(ValueError):
        arm.send([0.0] * 11)


def test_take_frame_skips_a_false_sync_inside_payload_bytes():
    # A header byte followed 41 bytes later by a footer byte, but with garbage between.
    bogus = bytes([dobot_v1.HEADER]) + b'\xff' * 40 + bytes([dobot_v1.FOOTER])
    buf = bytearray(bogus + telemetry_frame())
    values, rejected = _take_frame(buf)
    assert rejected == 1
    assert values == pytest.approx(POSE)
    assert buf == bytearray()


def test_take_frame_keeps_a_partial_frame_for_the_next_read():
    frame = telemetry_frame()
    buf = bytearray(b'junk' + frame[:20])
    assert _take_frame(buf) == (None, 0)
    buf += frame[20:]
    values, _ = _take_frame(buf)
    assert values == pytest.approx(POSE)
