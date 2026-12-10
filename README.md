# dobot-v1

[![CI](https://github.com/mertkan-k/dobot-v1/actions/workflows/ci.yml/badge.svg)](https://github.com/mertkan-k/dobot-v1/actions/workflows/ci.yml)

Python driver and web jog UI for the **original Dobot V1.0** robot arm: the Arduino
Mega controller running Dobot's stock `Dobot_V1.X` firmware over a 9600-baud framed
serial protocol.

> Looking for the **Dobot Magician**? That is a different protocol. Use
> [pydobot](https://pypi.org/project/pydobot/) instead.

> **Safety:** this library moves a physical arm. Keep the workspace clear, keep a hand
> near the power switch, and be careful with anything that drives the arm toward its
> limits.

## Install

```bash
pip install dobot-v1            # driver only (depends on pyserial)
pip install "dobot-v1[server]"  # plus the web jog UI (adds Flask)
```

Requires Python 3.11+.

## Quick start

```python
import dobot_v1

with dobot_v1.DobotV1('COM7') as arm:     # '/dev/ttyUSB0' on Linux
    pose = arm.status()                   # {'x': ..., 'y': ..., 'z': ..., 'r': ..., ...}
    print(pose)

    arm.send(dobot_v1.build_move_to(pose['x'], pose['y'], pose['z'] + 20, pose['r']))
    arm.status()                          # wait for the next frame before sending again
    arm.send(dobot_v1.build_move_to(pose['x'], pose['y'], pose['z'], pose['r'],
                                    gripper=dobot_v1.GRIPPER_CLOSED))
```

The `build_*` functions in `dobot_v1.protocol` are pure. They return the 10 payload
floats of a command frame and never touch the port, so you can use and test them
without hardware.

| Builder | Protocol state | What it does |
|---|---|---|
| `build_move_to` | 3 | Absolute cartesian target (+ claw position) |
| `build_move_to_joint` | 6 | Absolute joint-angle target |
| `build_relative_move` | 1 | Additive cartesian move |
| `build_trace_move` | 4 | Additive move with an explicit speed profile (pen / laser) |
| `build_jog` | 7 / 2 | Continuous linear / joint jog; `JOG_RELEASE` stops |
| `build_playback_config`, `build_teach_config`, `build_writing_config` | 9 | Speeds and accelerations |
| `build_end_effector`, `build_initial_angles` | 9 | Tool selection, pose correction |
| `build_speed_ratio` | 10 | Scale configured speeds by percentage |

## Web jog UI

```bash
dobot-server --port COM7          # or set DOBOT_PORT; then open http://127.0.0.1:5000
```

It supports keyboard jogging, click-to-go on the work surface with waypoints, gripper
open/close, parameter blocks, and a controller reset button. Only one program can hold
the serial port, so close DobotStudio first.

## Things the V1.0 firmware will do to you

The driver handles these for you, but you should know about them:

- **Connecting reboots the controller.** Opening a serial port normally asserts
  DTR/RTS, which resets the Mega and snaps the gripper. `DobotV1` keeps both lines low.
  Pass `reset=True` when you *do* want a reboot, which is also the only way to revive a
  controller that has stopped broadcasting.
- **Send at most one command per telemetry frame.** Each telemetry frame (~14 Hz) frees
  one slot in the controller's command FIFO. If you send faster, the FIFO overruns and
  the controller goes silent.
- **`MOVE_MOVJ` faults the kinematics.** The arm starts reporting NaN, which this
  library raises as `PoseFault`. Moves default to `MOVE_MOVL`. A `PoseFault` only
  clears with a reboot. If it comes back straight after one, move the arm by hand
  toward the middle of its reach.
- **Additive modes swap X and Y.** States 1 and 4 order their offsets Y, X, Z, while
  the target states use X, Y, Z. The builders take named `dx`/`dy`/`dz` arguments, so
  you don't have to remember this.
- **Commands can be silently dropped.** Check telemetry for arrival and resend when the
  arm has stalled short of the target.
- **The base has no slip ring.** One full turn is fine. More than that winds up the
  cabling.
- **Claw:** `GRIPPER_OPEN = 0`, `GRIPPER_CLOSED = 90`. The `is_grab` flag drives the
  air pump, not a servo claw.

The protocol reference is Dobot's *Dobot Communication Protocol* document for firmware
`Dobot_V1.X_XXX.hex`.

## Development

```bash
git clone https://github.com/mertkan-k/dobot-v1.git && cd dobot-v1
python -m venv .venv && . .venv/bin/activate     # Windows: .venv\Scripts\activate
pip install -e ".[server]" --group dev           # needs pip >= 25.1

pytest                 # unit tests, no hardware needed
ruff check . && ruff format --check .
mypy
```

### Hardware tests

The tests in `tests/hardware/` reboot and move the real arm, so `pytest` skips them by
default:

```bash
pytest -m hardware --port COM7 -v -s
```

## License

[MIT](LICENSE)
