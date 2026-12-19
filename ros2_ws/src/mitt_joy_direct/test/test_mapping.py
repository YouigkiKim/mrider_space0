# Copyright 2026 MRider contributors
# SPDX-License-Identifier: Apache-2.0
import math

import pytest

from mitt_joy_direct.mapping import ZERO_TAIL_S, JoyDirect, Limits, Mapping, stick_to_setpoint

LIM = Limits(math.radians(14.0), math.radians(18.9), 0.3, 0.2)
M = Mapping()  # steer axis 2, speed axis 1, deadman 4


def axes(steer=0.0, speed=0.0):
    a = [0.0] * 6
    a[M.axis_steer] = steer
    a[M.axis_speed] = speed
    return a


def buttons(lb=False):
    b = [0] * 12
    b[M.deadman_button] = 1 if lb else 0
    return b


def feed(c, t, steer=0.0, speed=0.0, lb=True, autonomous=True):
    c.on_joy(axes(steer, speed), buttons(lb), t)
    c.on_status(t, autonomous)
    return c.step(t)


def ready_core(t=0.0):
    """AUTONOMOUS, LB pressed with centered sticks: armed."""
    c = JoyDirect(M, LIM)
    assert feed(c, t).reason == 'driving'
    return c


def stopped(cmd):
    return cmd.publish and cmd.steering_angle == 0.0 and cmd.speed == 0.0


# --- the map itself ---------------------------------------------------------

def test_stick_map_signs_and_asymmetric_limits():
    assert stick_to_setpoint(1.0, 0.0, LIM) == (pytest.approx(math.radians(14.0)), 0.0)
    assert stick_to_setpoint(-1.0, 0.0, LIM)[0] == pytest.approx(-math.radians(18.9))
    assert stick_to_setpoint(0.0, 1.0, LIM)[1] == pytest.approx(0.3)
    assert stick_to_setpoint(0.0, -1.0, LIM)[1] == pytest.approx(-0.2)
    assert stick_to_setpoint(0.5, 0.5, LIM) == (pytest.approx(math.radians(7.0)), pytest.approx(0.15))


def test_stick_map_clamps_beyond_full_scale():
    assert stick_to_setpoint(3.0, -7.0, LIM) == (pytest.approx(math.radians(14.0)), pytest.approx(-0.2))


def test_stick_back_to_center_is_straight_stop():
    c = ready_core()
    cmd = feed(c, 0.1, -1.0, -0.9)
    assert cmd.steering_angle == pytest.approx(-math.radians(18.9))
    assert cmd.speed == pytest.approx(-0.18)
    assert stopped(feed(c, 0.2, 0.0, 0.0))


# --- rule 1: /joy gone or malformed -> zero tail, then silent -----------------

def test_no_joy_ever_is_zero_tail_then_silent():
    c = JoyDirect(M, LIM)
    c.on_status(0.0, True)
    assert stopped(c.step(0.0))
    assert stopped(c.step(ZERO_TAIL_S - 0.01))
    assert c.step(ZERO_TAIL_S).publish is False


def test_joy_timeout_sends_stop_tail_then_silent_and_disarms():
    c = ready_core()
    assert feed(c, 0.02, 0.5, 0.5).speed == pytest.approx(0.15)
    c.on_status(0.27, True)
    cmd = c.step(0.27)  # /joy last at 0.02: stale at 0.25 s
    assert stopped(cmd)  # the firmware's last command is a stop, not 0.15 m/s
    c.on_status(0.28 + ZERO_TAIL_S, True)
    assert c.step(0.28 + ZERO_TAIL_S).publish is False
    # Pad comes back with the stick still pushed: must re-center first.
    assert stopped(feed(c, 0.6, 0.5, 0.5))


def test_short_or_nan_joy_is_zero_tail_then_silent():
    c = JoyDirect(M, LIM)
    c.on_status(0.0, True)
    c.on_joy([0.0, 0.0], buttons(lb=True), 0.0)  # only 2 axes, steer axis is 2
    assert stopped(c.step(0.0))
    c.on_joy([0.0, 0.0], buttons(lb=True), ZERO_TAIL_S)
    c.on_status(ZERO_TAIL_S, True)
    assert c.step(ZERO_TAIL_S).publish is False
    c2 = JoyDirect(M, LIM)
    c2.on_status(0.0, True)
    c2.on_joy(axes(), [0, 0, 0], 0.0)  # no button 4
    assert stopped(c2.step(0.0))
    c3 = ready_core()
    c3.on_joy(axes(float('nan'), 0.5), buttons(lb=True), 0.1)
    c3.on_status(0.1, True)
    assert stopped(c3.step(0.1))
    c3.on_joy(axes(float('nan'), 0.5), buttons(lb=True), 0.11 + ZERO_TAIL_S)
    c3.on_status(0.11 + ZERO_TAIL_S, True)
    assert c3.step(0.11 + ZERO_TAIL_S).publish is False


# --- rule 2: receiver reporting no link -------------------------------------

def test_all_sticks_plus_one_is_no_link():
    c = ready_core()
    c.on_joy([1.0, 1.0, 1.0, 1.0, 0.0, 0.0], buttons(lb=True), 0.1)
    c.on_status(0.1, True)
    cmd = c.step(0.1)
    assert stopped(cmd) and 'not linked' in cmd.reason
    # Link back with the stick pushed: re-center first.
    assert stopped(feed(c, 0.2, 0.0, 0.8))


def test_no_link_check_off_for_x_mode():
    mx = Mapping(axis_steer=3, axis_speed=1, deadman_button=4, no_link_check=False)
    c = JoyDirect(mx, LIM)
    c.on_status(0.0, True)
    c.on_joy([0.0, 0.0, 1.0, 0.0, 0.0, 0.0], buttons(lb=True), 0.0)  # LT resting at +1.0
    assert c.step(0.0).reason == 'driving'
    c.on_status(0.1, True)
    c.on_joy([1.0, 0.9, 1.0, 1.0, 0.0, 0.0], buttons(lb=True), 0.1)
    cmd = c.step(0.1)
    assert cmd.reason == 'driving' and cmd.steering_angle == pytest.approx(math.radians(14.0))


# --- rule 3: status ---------------------------------------------------------

def test_no_status_sends_straight_stop():
    c = JoyDirect(M, LIM)
    c.on_joy(axes(1.0, 1.0 - 1e-3), buttons(lb=True), 0.0)
    assert stopped(c.step(0.0))


def test_status_timeout_sends_straight_stop_and_disarms():
    c = ready_core()
    assert feed(c, 0.2, 0.0, 0.9).speed == pytest.approx(0.27)
    c.on_joy(axes(0.0, 0.9), buttons(lb=True), 0.46)
    assert stopped(c.step(0.46))  # status last at 0.2, timeout 0.25
    assert stopped(feed(c, 0.5, 0.0, 0.9))  # status back, stick still pushed


# --- rule 4: firmware mode --------------------------------------------------

def test_not_autonomous_is_straight_stop_and_entry_needs_center():
    c = JoyDirect(M, LIM)
    assert stopped(feed(c, 0.0, 0.0, 0.0, autonomous=False))
    assert stopped(feed(c, 0.1, 0.0, 0.8, autonomous=False))  # MANUAL_RC, stick pushed
    # RC switches to AUTO with the pad stick still pushed: no jump.
    assert stopped(feed(c, 0.2, 0.0, 0.8, autonomous=True))
    assert feed(c, 0.3, 0.0, 0.0).reason == 'driving'
    assert feed(c, 0.4, 0.0, 0.8).speed == pytest.approx(0.24)


def test_leaving_autonomous_disarms():
    c = ready_core()
    assert feed(c, 0.1, 0.0, 0.5).speed == pytest.approx(0.15)
    assert stopped(feed(c, 0.2, 0.0, 0.5, autonomous=False))  # RC override
    assert stopped(feed(c, 0.3, 0.0, 0.5, autonomous=True))


# --- rule 5: deadman and arming ---------------------------------------------

def test_deadman_released_is_straight_stop():
    c = ready_core()
    assert stopped(feed(c, 0.1, 1.0, 0.9, lb=False))


def test_deadman_pressed_with_stick_pushed_waits_for_center():
    c = JoyDirect(M, LIM)
    assert stopped(feed(c, 0.0, 0.0, 0.8))
    assert feed(c, 0.1, 0.05, 0.05).reason == 'driving'
    assert feed(c, 0.2, 0.0, 0.8).speed == pytest.approx(0.24)


def test_release_and_repress_with_stick_pushed_needs_center_again():
    c = ready_core()
    feed(c, 0.1, 0.0, 0.9, lb=False)
    assert stopped(feed(c, 0.2, 0.0, 0.9, lb=True))


# --- rule 7: frozen report --------------------------------------------------

def test_frozen_report_with_speed_stops_and_disarms():
    c = ready_core()
    assert feed(c, 0.1, 0.0, 0.6).speed == pytest.approx(0.18)
    # joy_node keeps re-publishing the same report (autorepeat), nothing changes.
    assert feed(c, 2.0, 0.0, 0.6).speed == pytest.approx(0.18)  # 1.9 s unchanged
    cmd = feed(c, 2.1, 0.0, 0.6)  # 2.0 s unchanged
    assert stopped(cmd) and 'frozen' in cmd.reason
    assert stopped(feed(c, 2.2, 0.0, 0.61))  # a change alone does not re-arm
    assert feed(c, 2.3, 0.0, 0.0).reason == 'driving'


def test_frozen_report_with_speed_zero_keeps_steering():
    c = ready_core()
    feed(c, 0.1, 0.5, 0.0)
    cmd = feed(c, 5.0, 0.5, 0.0)  # steering only, unchanged for 4.9 s
    assert cmd.reason == 'driving'
    assert cmd.steering_angle == pytest.approx(math.radians(7.0))


def test_changing_report_keeps_driving():
    c = ready_core()
    t, v = 0.1, 0.60
    for _ in range(60):  # 6 s of a real hand: the value wobbles
        cmd = feed(c, t, 0.0, v)
        assert cmd.reason == 'driving'
        t += 0.1
        v = 0.61 if v == 0.60 else 0.60
