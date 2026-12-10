"""Background controller that owns the Dobot's serial port.

A single background thread owns the serial port: it reads telemetry continuously and
drives the arm, either with the firmware's continuous jog mode while a key is held or
with absolute moves otherwise. HTTP handlers only mutate state, never touch the port.
"""

import logging
import math
import threading
import time
from collections import deque

import serial

import dobot_v1

# The arm goes quiet while it is stepping motors, so a short silence is normal and must
# not be mistaken for a lost connection - rebooting mid-move is both jarring and useless.
STATUS_TIMEOUT = 3.0
RECONNECT_DELAY = 2.0
IDLE_DELAY = 0.5
FAILURES_BEFORE_RESET = 5
MAX_POSE_FAULTS = 3  # past this, rebooting is just a loop - the arm needs moving by hand

COMMAND_MIN_INTERVAL = 0.15
ARRIVAL_TOLERANCE = 0.5  # mm/degrees; must stay below the smallest usable jog step
# The firmware silently drops commands, so a target can sit unreached forever. Resend
# once the arm has made no progress for this long and still is not there.
STALL_RESEND = 1.2
MOVING_WINDOW = 0.6  # no telemetry change for this long means the arm is parked
POSE_KEYS = ('x', 'y', 'z', 'r')
MAX_STEP = 25.0  # mm or degrees per jog request

# The base has no slip ring: a full turn is fine, two would wind the cabling up. Joint
# jog bypasses the firmware's cartesian workspace check, so this is the only thing
# stopping it. Telemetry accumulates rather than wrapping, so the test is just on size.
BASE_TRAVEL_LIMIT = 360.0

# Continuous jog (protocol state 7). Holding a key drives the arm until released, which
# is smooth, unlike chaining absolute moves that each accelerate and stop.
JOG_SPEED = 50.0
JOG_REFRESH = 0.25  # re-assert the jog so it never outlives the key being held
# The same axis codes mean cartesian axes in linear mode and joints in joint mode:
# x -> joint 1 (base), y -> joint 2 (rear arm), z -> joint 3 (fore arm).
JOG_CODES = {
    ('x', 1): dobot_v1.JOG_X_POS, ('x', -1): dobot_v1.JOG_X_NEG,
    ('y', 1): dobot_v1.JOG_Y_POS, ('y', -1): dobot_v1.JOG_Y_NEG,
    ('z', 1): dobot_v1.JOG_Z_POS, ('z', -1): dobot_v1.JOG_Z_NEG,
    ('r', 1): dobot_v1.JOG_SERVO_POS, ('r', -1): dobot_v1.JOG_SERVO_NEG,
}

# No movement checks here on purpose. The arm has no mechanical stops, the firmware
# clamps its own joints, and it recovers from kinematics faults by rebooting - so any
# limit on this side was a guess that only ever refused motion the arm could manage.

AXES = {
    'x': 'front / back',
    'y': 'left / right',
    'z': 'up / down',
    'r': 'wrist rotate',
}

GRIPPER_ACTIONS = {
    'open': dobot_v1.GRIPPER_OPEN,
    'close': dobot_v1.GRIPPER_CLOSED,
}

# Spec 2.3.3: speeds, accelerations and the tool setting live in parameter blocks that
# are supposed to be written before any move is commanded. Each entry maps the block name
# to its builder and the arguments that builder takes, in order.
CONFIG_BLOCKS = {
    'playback': (dobot_v1.build_playback_config,
                 ('joint_speed', 'joint_accel', 'wrist_speed', 'wrist_accel',
                  'linear_speed', 'linear_accel', 'pause', 'jump_height')),
    'teach': (dobot_v1.build_teach_config,
              ('joint_speed', 'joint_accel', 'wrist_speed', 'wrist_accel',
               'linear_speed', 'linear_accel')),
    'writing': (dobot_v1.build_writing_config, ('acceleration',)),
    'ratio': (dobot_v1.build_speed_ratio,
              ('playback_accel_pct', 'playback_speed_pct', 'teach_speed_pct')),
    'effector': (dobot_v1.build_end_effector, ('kind',)),
    'initial_angles': (dobot_v1.build_initial_angles, ('rear_arm', 'fore_arm')),
}

# The spec gives no units or ranges for most parameters, so this is only a typo guard.
CONFIG_LIMIT = 10000.0
PERCENT_FIELDS = frozenset({'playback_accel_pct', 'playback_speed_pct', 'teach_speed_pct'})
EFFECTOR_KINDS = (dobot_v1.EFFECTOR_SUCTION, dobot_v1.EFFECTOR_GRIPPER,
                  dobot_v1.EFFECTOR_LASER)

log = logging.getLogger(__name__)


def config_args(block, values):
    """Validate one config block's values and return them in builder order."""
    names = CONFIG_BLOCKS[block][1]
    args = []
    for name in names:
        try:
            value = float(values[name])
        except (KeyError, TypeError, ValueError):
            raise ValueError(f'{block}.{name} must be a number') from None
        if not math.isfinite(value):
            raise ValueError(f'{block}.{name} must be finite')
        if name in PERCENT_FIELDS and not 1.0 <= value <= 100.0:
            raise ValueError(f'{block}.{name} must be a percentage between 1 and 100')
        if name == 'kind' and value not in EFFECTOR_KINDS:
            raise ValueError(f'{block}.{name} must be one of {list(EFFECTOR_KINDS)}')
        if abs(value) > CONFIG_LIMIT:
            raise ValueError(f'{block}.{name} must be at most {CONFIG_LIMIT}')
        args.append(value)
    return args


class ArmController:
    """Owns the serial connection, the jog target and the claw position."""

    def __init__(self, port):
        self._port = port
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._device = None
        self._telemetry = None
        self._target = None
        self._error = None
        self._motion_enabled = True
        self._reset_requested = False
        self._failures = 0
        self._pose_faults = 0
        self._last_sent = None
        self._last_sent_at = 0.0
        self._last_progress_at = 0.0
        self._jog_code = None
        self._jog_speed = JOG_SPEED
        self._jog_linear = True
        self._jog_sent_at = 0.0
        # Glue the target to the live pose until the arm stops moving on its own.
        self._follow_telemetry = False
        self._gripper_value = dobot_v1.GRIPPER_OPEN
        self._hold_wrist = True
        self._notice = None
        self._waypoints = deque()
        self._config = {}
        self._pending = deque()
        self._thread = threading.Thread(target=self._run, name='dobot-io', daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=5.0)

    # --- state shared with the HTTP handlers ------------------------------

    def snapshot(self):
        with self._lock:
            return {
                'connected': self._device is not None and self._telemetry is not None,
                'motion_enabled': self._motion_enabled,
                'telemetry': self._telemetry,
                'target': self._target,
                'waypoints': list(self._waypoints),
                'gripper': 'closed' if self._gripper_value else 'open',
                'hold_wrist': self._hold_wrist,
                'notice': self._notice,
                'config': self._config,
                'error': self._error,
            }

    def goto(self, x, y, append=False):
        """Send the arm to a point on the work surface, keeping its height and wrist.

        Queueing here rather than firing every click at the controller keeps us inside its
        command FIFO, which wedges if it overflows.
        """
        with self._lock:
            if self._telemetry is None:
                raise RuntimeError('no telemetry yet - the arm is not connected')
            if append and self._target is not None:
                self._waypoints.append({'x': x, 'y': y})
            else:
                self._waypoints.clear()
                base = self._target_from(self._telemetry)
                base['x'], base['y'] = x, y
                self._target = base
        return self.snapshot()

    def clear_path(self):
        with self._lock:
            self._waypoints.clear()
            # Track the arm while it finishes the leg it is on, so cancelling cannot
            # leave the target behind it and drag it back.
            self._follow_telemetry = True
        return self.snapshot()

    def jog(self, axis, delta):
        with self._lock:
            if self._telemetry is None:
                raise RuntimeError('no telemetry yet - the arm is not connected')
            # Re-base on where the arm actually is whenever it is parked, so a dropped
            # command can never leave the target stranded ahead of the arm. While it is
            # travelling, keep accumulating so holding a key still adds up.
            moving = time.monotonic() - self._last_progress_at < MOVING_WINDOW
            base = (dict(self._target) if moving and self._target is not None
                    else self._target_from(self._telemetry))
            base[axis] += delta
            self._target = base
        return self.snapshot()

    def start_jog(self, axis, direction, speed=JOG_SPEED, linear=True):
        """Begin continuous motion along one axis until stop_jog is called."""
        code = JOG_CODES.get((axis, direction))
        if code is None:
            raise RuntimeError(f'cannot jog {axis!r} in direction {direction}')
        with self._lock:
            if self._telemetry is None:
                raise RuntimeError('no telemetry yet - the arm is not connected')
            self._jog_code = code
            self._jog_speed = speed
            self._jog_linear = linear
            self._jog_sent_at = 0.0
            self._notice = None
        return self.snapshot()

    def stop_jog(self):
        with self._lock:
            # snapshot() takes the same non-reentrant lock, so it must stay outside this
            # block - returning from in here deadlocks the whole server.
            if self._jog_code is not None:
                self._jog_code = None
                self._pending.append(dobot_v1.build_jog(dobot_v1.JOG_RELEASE))
                # The arm decelerates for a while yet. Track it until it settles, or the
                # pose stream would haul it back to where it was when the key came up.
                self._follow_telemetry = True
        return self.snapshot()

    def gripper(self, action):
        """Open or close the claw.

        The claw rides in GripperValue of a target move; a command at the current pose
        is enough, so this needs no accompanying motion.
        """
        with self._lock:
            if self._device is None or self._telemetry is None:
                raise RuntimeError('no telemetry yet - the arm is not connected')
            # Remembered so later pose commands do not spring the claw back open.
            self._gripper_value = GRIPPER_ACTIONS[action]
            pose = self._telemetry
            self._pending.append(dobot_v1.build_move_to(
                pose['x'], pose['y'], pose['z'], pose['r'],
                gripper=self._gripper_value))
        return self.snapshot()

    def sync_target_to_arm(self):
        """Discard jog distance the arm has not covered and aim at where it actually is."""
        with self._lock:
            if self._telemetry is None:
                raise RuntimeError('no telemetry yet - the arm is not connected')
            self._target = self._target_from(self._telemetry)
            self._last_sent = dict(self._target)
        return self.snapshot()

    def configure(self, block, args):
        """Queue one parameter-block write (spec 2.3.3).

        Config frames do not move the arm, so they go out even with motion disabled.
        """
        builder, names = CONFIG_BLOCKS[block]
        with self._lock:
            if self._device is None:
                raise RuntimeError('not connected - nothing to configure')
            self._pending.append(builder(*args))
            self._config[block] = dict(zip(names, args, strict=True))
            if block == 'initial_angles':
                # This rewrites the controller's idea of where it is, so the pose stream
                # would otherwise haul the arm toward a target computed from the old one.
                self._follow_telemetry = True
        return self.snapshot()

    def set_motion_enabled(self, enabled):
        with self._lock:
            self._motion_enabled = bool(enabled)
            self._last_sent = None
            if self._motion_enabled and self._telemetry is not None:
                self._target = self._target_from(self._telemetry)
        return self.snapshot()

    def set_hold_wrist(self, enabled):
        """Whether a move keeps the claw's world angle, which costs a wrist counter-turn."""
        with self._lock:
            self._hold_wrist = bool(enabled)
        return self.snapshot()

    def request_reset(self):
        with self._lock:
            self._reset_requested = True
        return self.snapshot()

    # --- serial thread ----------------------------------------------------

    @staticmethod
    def _target_from(telemetry):
        return {k: telemetry[k] for k in POSE_KEYS}

    def _disconnect(self, error):
        if self._device is not None:
            try:
                self._device.close()
            except serial.SerialException:
                pass
        with self._lock:
            self._device = None
            self._telemetry = None
            self._last_sent = None
            # The target survives a dropout: the arm has not moved, so it is still where
            # the user pointed it. Only a reboot invalidates it (see _connect).
            self._error = error

    def _run(self):
        while not self._stop.is_set():
            with self._lock:
                # _connect consumes the reset request, but it only runs when the device is
                # gone - so drop the connection here or the request is silently ignored.
                reset_now = self._reset_requested and self._device is not None
            if reset_now:
                log.info('Reset requested; dropping the connection to force a reboot')
                self._disconnect(None)
                continue
            try:
                if self._device is None:
                    self._connect()
                self._poll()
            except dobot_v1.PoseFault as exc:
                # Retrying cannot help - the controller keeps sending NaN until it reboots.
                self._pose_faults += 1
                log.warning('Pose fault (%d): %s', self._pose_faults, exc)
                if self._pose_faults > MAX_POSE_FAULTS:
                    self._disconnect(
                        'The arm keeps faulting straight after a reboot, so it is parked in a '
                        'pose its kinematics cannot solve - usually at full extension. Move it '
                        'by hand toward the middle of its reach, then press "Reset controller".'
                    )
                    self._stop.wait(RECONNECT_DELAY)
                    continue
                with self._lock:
                    self._reset_requested = True
                self._disconnect(str(exc))
            except (TimeoutError, serial.SerialException, OSError) as exc:
                self._failures += 1
                log.warning('Dobot I/O problem (%d): %s', self._failures, exc)
                self._disconnect(str(exc))
                self._stop.wait(RECONNECT_DELAY)

    def _connect(self):
        with self._lock:
            # A deliberate reset is the only way to revive a wedged controller, but it
            # reboots the Mega and cycles the gripper, so never do it unprompted.
            reset = self._reset_requested or self._failures >= FAILURES_BEFORE_RESET
            self._reset_requested = False
        log.info('Connecting to %s (reset=%s)', self._port, reset)
        device = dobot_v1.DobotV1(self._port, reset=reset)
        if reset:
            self._failures = 0
        with self._lock:
            self._device = device
            if reset:
                # A reboot re-zeroes the reported pose, so the old target is meaningless.
                self._target = None

    def _poll(self):
        # Blocks until the next broadcast frame, which paces this loop at ~14 Hz.
        telemetry = self._device.status(timeout=STATUS_TIMEOUT)
        self._failures = 0
        self._pose_faults = 0
        with self._lock:
            now = time.monotonic()
            if self._telemetry is None or any(
                    abs(telemetry[k] - self._telemetry[k]) > 0.3 for k in POSE_KEYS):
                self._last_progress_at = now
            self._telemetry = telemetry
            self._error = None
            if (self._jog_code in (dobot_v1.JOG_X_POS, dobot_v1.JOG_X_NEG)
                    and not self._jog_linear
                    and abs(telemetry['base']) >= BASE_TRAVEL_LIMIT):
                self._jog_code = None
                self._pending.append(dobot_v1.build_jog(dobot_v1.JOG_RELEASE))
                self._follow_telemetry = True
                self._notice = (
                    f'Base stopped at {telemetry["base"]:.0f} deg - any further and it would '
                    'wind up its own cabling. Jog it back the other way.'
                )
            if self._target is None:
                self._target = self._target_from(telemetry)
                # Seed last-sent too: after a reboot the arm may be parked somewhere its
                # kinematics cannot solve, and re-commanding that pose just faults again.
                self._last_sent = dict(self._target)
                self._last_sent_at = now
            if self._follow_telemetry:
                self._target = self._target_from(telemetry)
                self._last_sent = dict(self._target)
                if now - self._last_progress_at >= MOVING_WINDOW:
                    self._follow_telemetry = False
            target = dict(self._target)
            gripper_value = self._gripper_value
            # One command per frame, so a queued gripper action defers the pose stream.
            pending = self._pending.popleft() if self._pending else None
            if pending is not None:
                # Space it like any other command: this firmware has no command buffer,
                # and a queued action followed straight away by a pose command put two
                # frames on the wire ~70 ms apart.
                self._last_sent_at = now
            jog_code = self._jog_code
            jog_speed = self._jog_speed
            jog_linear = self._jog_linear
            jog_due = (
                pending is None
                and jog_code is not None
                and self._motion_enabled
                and now - self._jog_sent_at >= JOG_REFRESH
            )
            if jog_due:
                self._jog_sent_at = now
                # While jogging the arm steers itself; keep the target under it so the
                # pose stream does not fight the jog or lurch when the key is released.
                self._target = self._target_from(telemetry)
                self._last_sent = dict(self._target)
            arrived = all(abs(telemetry[k] - target[k]) <= ARRIVAL_TOLERANCE
                          for k in POSE_KEYS)
            if arrived and self._waypoints and self._motion_enabled:
                step = self._waypoints.popleft()
                self._target = dict(target, x=step['x'], y=step['y'])
                target = dict(self._target)
                arrived = False
            # A new target always goes out, however small the step. Arrival only decides
            # whether an unacknowledged one is worth resending.
            stalled = not arrived and now - self._last_progress_at >= STALL_RESEND
            send = (
                pending is None
                and jog_code is None
                and self._motion_enabled
                and (target != self._last_sent or stalled)
                and now - self._last_sent_at >= COMMAND_MIN_INTERVAL
            )
            if send:
                self._last_sent = target
                self._last_sent_at = now
            if self._hold_wrist:
                move_r = target['r']
            else:
                # Hold joint 4 still instead: let the commanded world angle swing with the
                # base, rather than making the firmware counter-rotate the wrist to pin it.
                swing = (math.degrees(math.atan2(target['y'], target['x']))
                         - telemetry['base'])
                move_r = telemetry['r'] + (swing + 180.0) % 360.0 - 180.0
        if pending is not None:
            self._device.send(pending)
        elif jog_due:
            self._device.send(dobot_v1.build_jog(jog_code, speed=jog_speed,
                                                 linear=jog_linear))
        elif send:
            self._device.send(dobot_v1.build_move_to(
                target['x'], target['y'], target['z'], move_r,
                gripper=gripper_value))
