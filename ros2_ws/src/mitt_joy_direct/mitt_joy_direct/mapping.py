# Copyright 2026 MRider contributors
# SPDX-License-Identifier: Apache-2.0
"""Gamepad stick position -> DbwCommand setpoints, with no ROS in it (tested in test/).

The stick position IS the setpoint: the right stick's left-right deflection is the
steering angle and the left stick's fore-aft deflection is the speed. Let go of a
stick and it springs back to center, so the setpoint goes back to straight / stop.
The closed loops (steering position, drive speed) run on the Teensy; this only
chooses what they track.

"Straight/stop" below means publishing steering 0, speed 0. "Silent" means
publishing nothing: the firmware then sees no command for 500 ms and drops to
ESTOP (docs/design/safety.md failsafe row 1). Every switch to silent is preceded
by ZERO_TAIL_S of straight/stop, so the last setpoint the firmware holds for
those 500 ms is a stop, not whatever the stick said last.

Rules, in the order step() applies them. Every rule except 6 also disarms (see 5):
  1. No /joy for joy_timeout_s, or a /joy that is too short or not finite: silent.
     This catches joy_node dying or the USB receiver being pulled, NOT the pad
     losing its radio link: with the receiver plugged in, joy_node keeps
     re-publishing the receiver's last report at its autorepeat rate. Rules 2 and
     7 are the guards for that case.
  2. All four stick axes exactly +1.0 (D mode only, Mapping.no_link_check):
     straight/stop. That is what this team's F710 receiver reported with the pad
     asleep (2026-12-20). Both thumbs pushed hard into the upper-left corners read
     the same and also stop; in X mode axis 2 is a trigger resting at +1.0, so
     the check is off there (its no-link pattern is not measured).
  3. No /mitt/dbw/status for status_timeout_s (or never): straight/stop.
     safety.md failsafe row 2: the laptop stops asking for motion when it cannot
     see the vehicle.
  4. Firmware not in AUTONOMOUS: straight/stop. The firmware enters AUTONOMOUS on
     the RC SwC edge with any fresh command; sending zeros until then (and arming
     only afterwards, rule 5) means the entry never jumps to a pushed stick.
  5. Deadman (LB) not held: straight/stop. Same rule as mitt_control
     teleop.launch.py: nothing moves unless a human is holding the button.
     Arming: with LB held, both sticks must be centered once before any setpoint
     goes out; any rule above disarms, so after it clears the sticks must come
     back to center again.
  6. Map the sticks.
  7. ...but if the speed setpoint is nonzero and the pad's report has not changed
     at all for frozen_timeout_s: straight/stop and disarm (a frozen report is
     what a lost radio link looks like). A hand on a stick moves it; a stick held
     hard against its stop reads exactly +/-1.0 and does trip this - ease off it,
     and for a steady-state speed test set speed_fwd_max to the test speed and
     hold the stick just short of the stop. How long a held, partly deflected
     stick really stays unchanged is still to be measured on the bench.
"""

from dataclasses import dataclass
import math

ZERO_TAIL_S = 0.1  # straight/stop published for this long before going silent


@dataclass(frozen=True)
class Mapping:
    axis_steer: int = 2      # right stick left-right on the F710 in D mode (measured 2026-12-20)
    axis_speed: int = 1      # left stick fore-aft (both modes)
    deadman_button: int = 4  # LB (both modes)
    center_band: float = 0.10  # |axis| below this counts as centered for arming
    no_link_check: bool = True  # rule 2; D mode only (X mode: axis 2 is a trigger at +1.0)


@dataclass(frozen=True)
class Limits:
    steer_left_max_rad: float   # full left stick (> 0, left is + in DbwCommand)
    steer_right_max_rad: float  # full right stick, as a magnitude (> 0)
    speed_fwd_max: float        # full forward stick, m/s (> 0)
    speed_rev_max: float        # full back stick, m/s, as a magnitude (> 0)


@dataclass(frozen=True)
class Command:
    publish: bool
    steering_angle: float = 0.0
    speed: float = 0.0
    reason: str = ''


def _clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def stick_to_setpoint(steer_axis, speed_axis, limits):
    """Pure map. Stick + (left, forward) -> steering + (left) and speed + (forward)."""
    s = _clamp(steer_axis, -1.0, 1.0)
    v = _clamp(speed_axis, -1.0, 1.0)
    steering = s * (limits.steer_left_max_rad if s > 0.0 else limits.steer_right_max_rad)
    speed = v * (limits.speed_fwd_max if v > 0.0 else limits.speed_rev_max)
    return steering, speed


class JoyDirect:
    """Holds the last /joy and /mitt/dbw/status; step() returns what to publish."""

    def __init__(self, mapping, limits, joy_timeout_s=0.25, status_timeout_s=0.25,
                 frozen_timeout_s=2.0):
        self.mapping = mapping
        self.limits = limits
        self.joy_timeout_s = joy_timeout_s
        self.status_timeout_s = status_timeout_s
        self.frozen_timeout_s = frozen_timeout_s
        self._axes = None
        self._buttons = None
        self._joy_t = None
        self._joy_key = None
        self._joy_change_t = None
        self._status_t = None
        self._autonomous = False
        self._ready = False
        self._silent_since = None

    def on_joy(self, axes, buttons, now):
        self._axes = list(axes)
        self._buttons = list(buttons)
        self._joy_t = now
        key = (tuple(self._axes), tuple(self._buttons))
        if key != self._joy_key:
            self._joy_key = key
            self._joy_change_t = now

    def on_status(self, now, autonomous):
        self._status_t = now
        self._autonomous = bool(autonomous)

    def _stop(self, reason):
        self._ready = False
        self._silent_since = None
        return Command(True, 0.0, 0.0, reason)

    def _silent(self, reason, now):
        self._ready = False
        if self._silent_since is None:
            self._silent_since = now
        if now - self._silent_since < ZERO_TAIL_S:
            return Command(True, 0.0, 0.0, reason)
        return Command(False, 0.0, 0.0, reason)

    def step(self, now):
        m = self.mapping
        # Rule 1.
        if self._joy_t is None or now - self._joy_t >= self.joy_timeout_s:
            return self._silent('no /joy: stop, then silent (firmware ESTOPs after 500 ms)', now)
        need_axes = max(m.axis_steer, m.axis_speed) + 1
        if len(self._axes) < need_axes or len(self._buttons) <= m.deadman_button:
            return self._silent('/joy too short for the axis/button mapping: stop, then silent', now)
        steer_axis = self._axes[m.axis_steer]
        speed_axis = self._axes[m.axis_speed]
        if not (math.isfinite(steer_axis) and math.isfinite(speed_axis)):
            return self._silent('/joy axis not finite: stop, then silent', now)
        # Rule 2.
        if m.no_link_check and len(self._axes) >= 4 and all(a == 1.0 for a in self._axes[:4]):
            return self._stop('all four stick axes +1.0 (pad not linked, or both sticks '
                              'hard in the upper-left corner): straight/stop')
        # Rule 3.
        if self._status_t is None or now - self._status_t >= self.status_timeout_s:
            return self._stop('no /mitt/dbw/status: straight/stop')
        # Rule 4.
        if not self._autonomous:
            return self._stop('firmware not AUTONOMOUS: straight/stop')
        # Rule 5.
        if self._buttons[m.deadman_button] != 1:
            return self._stop('LB released: straight/stop')
        self._silent_since = None
        if not self._ready:
            if abs(steer_axis) < m.center_band and abs(speed_axis) < m.center_band:
                self._ready = True
            else:
                return Command(True, 0.0, 0.0, 'LB held with a stick pushed: center both sticks')
        # Rule 6.
        steering, speed = stick_to_setpoint(steer_axis, speed_axis, self.limits)
        # Rule 7.
        if speed != 0.0 and now - self._joy_change_t >= self.frozen_timeout_s:
            return self._stop('pad report frozen (radio link lost?): straight/stop, '
                              'center the sticks to re-arm')
        return Command(True, steering, speed, 'driving')
