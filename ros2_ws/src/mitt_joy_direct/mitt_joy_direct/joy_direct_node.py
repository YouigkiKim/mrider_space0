# Copyright 2026 MRider contributors
# SPDX-License-Identifier: Apache-2.0
"""joy_direct: gamepad sticks -> /mitt/dbw/command, straight to the Teensy.

A bench tool for the firmware's closed loops (steering position, drive speed),
used before the ros2_control stack (mitt_hardware, ackermann controller) exists.
It bypasses that stack on purpose: the setpoint the firmware sees is exactly the
stick position, so what the wheels do is the firmware's doing alone.

    cd ros2_ws && MITT_VEHICLE=2 source setup_env.sh
    export ROS_LOCALHOST_ONLY=0   # the micro-ROS agent ignores =1, so its topics are invisible
    ros2 launch mitt_joy_direct joy_direct.launch.py

Rules (mapping.py): setpoints go out only in AUTONOMOUS, with LB held, after both
sticks were centered once; otherwise straight/stop. No /joy -> straight/stop for
0.1 s, then nothing (firmware ESTOPs after 500 ms). A pad report that stops
changing while the speed setpoint is nonzero (a lost radio link) -> straight/stop.

The firmware only acts on these commands in AUTONOMOUS (RC SwC: KILL -> MANUAL
to arm, then AUTO). An RC stick past 30% takes the car back (MANUAL_RC), and the
E-stop and the relay MUX stay the real authority (docs/design/safety.md).
"""

import math
import signal
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.signals import SignalHandlerOptions

from mitt_msgs.msg import DbwCommand, DbwStatus
from sensor_msgs.msg import Joy

from mitt_joy_direct.mapping import JoyDirect, Limits, Mapping

# Firmware clamps (firmware/mitt_dbw/include/config/mitt_config.h): the command is
# clamped to +/-0.3927 rad and +1.0 / -0.5 m/s there anyway; refusing larger
# parameters here keeps the stick-to-setpoint scale honest.
FW_STEER_MAX_RAD = 0.3927
FW_SPEED_FWD_MAX = 1.0
FW_SPEED_REV_MAX = 0.5
MIN_RATE_HZ = 50.0   # DbwCommand.msg: published at >= 50 Hz
MAX_RATE_HZ = 100.0  # the micro-ROS serial link (115200 baud) also carries status and IMU

MODE_NAMES = {0: 'ESTOP', 1: 'MANUAL_RC', 2: 'AUTONOMOUS'}
FAULT_NAMES = [(1, 'ENCODER'), (2, 'STALE'), (4, 'AT_LIMIT'), (8, 'STALL'),
               (16, 'RC_LOSS'), (32, 'OVER_CURRENT')]


def _faults(bits):
    names = [n for b, n in FAULT_NAMES if bits & b]
    return '|'.join(names) if names else '-'


class JoyDirectNode(Node):

    def __init__(self):
        super().__init__('joy_direct')
        p = self.declare_parameter
        axis_steer = p('axis_steer', 2).value
        axis_speed = p('axis_speed', 1).value
        deadman = p('deadman_button', 4).value
        center_band = p('center_band', 0.10).value
        no_link_check = p('no_link_check', True).value
        left_deg = p('steer_left_max_deg', 14.0).value
        right_deg = p('steer_right_max_deg', 18.9).value
        fwd = p('speed_fwd_max', 0.3).value
        rev = p('speed_rev_max', 0.2).value
        rate = p('rate_hz', 50.0).value
        joy_timeout = p('joy_timeout_s', 0.25).value
        status_timeout = p('status_timeout_s', 0.25).value
        frozen_timeout = p('frozen_timeout_s', 2.0).value

        limits = Limits(math.radians(left_deg), math.radians(right_deg), fwd, rev)
        problems = []
        steer_top_deg = math.degrees(FW_STEER_MAX_RAD)
        for name, val, top in (('steer_left_max_deg', left_deg, steer_top_deg),
                               ('steer_right_max_deg', right_deg, steer_top_deg),
                               ('speed_fwd_max', fwd, FW_SPEED_FWD_MAX),
                               ('speed_rev_max', rev, FW_SPEED_REV_MAX)):
            if not (math.isfinite(val) and 0.0 <= val <= top):
                problems.append(f'{name} must be within 0..{top:.4g} (firmware clamp)')
        if not MIN_RATE_HZ <= rate <= MAX_RATE_HZ:
            problems.append(f'rate_hz must be in [{MIN_RATE_HZ:.0f}, {MAX_RATE_HZ:.0f}] '
                            '(DbwCommand.msg minimum; the 115200-baud link)')
        if not (0.1 <= joy_timeout < 0.5 and 0.0 < status_timeout <= 0.25):
            problems.append('joy_timeout_s must be in [0.1, 0.5) (joy_node repeats at 20 Hz) and '
                            'status_timeout_s in (0, 0.25] (safety.md failsafe rows 1-2)')
        if not 0.0 < center_band <= 0.2:
            problems.append('center_band must be in (0, 0.2] (arm-from-center rule)')
        if not 0.5 <= frozen_timeout <= 3.0:
            problems.append('frozen_timeout_s must be in [0.5, 3.0] (lost-link guard)')
        if min(axis_steer, axis_speed, deadman) < 0 or axis_steer == axis_speed:
            problems.append('axis_steer, axis_speed, deadman_button must be >= 0, axes distinct')
        if problems:
            raise ValueError('joy_direct: ' + '; '.join(problems))

        self.core = JoyDirect(Mapping(axis_steer, axis_speed, deadman, center_band,
                                      bool(no_link_check)), limits,
                              joy_timeout, status_timeout, frozen_timeout)

        be1 = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        # The firmware subscribes and publishes best-effort; a reliable subscription
        # here would silently receive nothing from it.
        self.pub = self.create_publisher(DbwCommand, '/mitt/dbw/command', be1)
        self.create_subscription(Joy, '/joy', self._on_joy, be1)
        self.create_subscription(DbwStatus, '/mitt/dbw/status', self._on_status, be1)
        # Steady clock: a system-time step (WSL resync, NTP) must not pause the stream.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / rate, self._tick, clock=steady)
        self.create_timer(0.5, self._report, clock=steady)

        self.status = None
        self.last_cmd = None
        self.last_reason = None
        self.sent = 0
        self.get_logger().info(
            f'steer stick axis {axis_steer} (left +{left_deg:.1f} deg / right -{right_deg:.1f} deg), '
            f'speed stick axis {axis_speed} (+{fwd:.2f} / -{rev:.2f} m/s), deadman button {deadman}, '
            f'{rate:.0f} Hz')

    def _on_joy(self, msg):
        self.core.on_joy(msg.axes, msg.buttons, time.monotonic())

    def _on_status(self, msg):
        self.status = msg
        self.core.on_status(time.monotonic(), msg.mode == DbwStatus.MODE_AUTONOMOUS)

    def _tick(self):
        cmd = self.core.step(time.monotonic())
        if cmd.reason != self.last_reason:
            if 'frozen' in cmd.reason or 'not linked' in cmd.reason:
                self.get_logger().warn(cmd.reason)
            else:
                self.get_logger().info(cmd.reason)
            self.last_reason = cmd.reason
        self.last_cmd = cmd
        if not cmd.publish:
            return
        out = DbwCommand()
        out.stamp = self.get_clock().now().to_msg()
        out.steering_angle = float(cmd.steering_angle)
        out.speed = float(cmd.speed)
        self.pub.publish(out)
        self.sent += 1

    def publish_stop(self, times=3):
        """Straight/stop, sent on shutdown so the firmware's last command is a stop."""
        for _ in range(times):
            out = DbwCommand()
            out.stamp = self.get_clock().now().to_msg()
            self.pub.publish(out)

    def _report(self):
        c = self.last_cmd
        s = self.status
        cmd_txt = (f'cmd steer {math.degrees(c.steering_angle):+6.1f} deg speed {c.speed:+.2f} m/s'
                   if c and c.publish else 'cmd -- (not publishing)')
        if s is None:
            st_txt = 'status --'
        else:
            st_txt = (f'{MODE_NAMES.get(s.mode, s.mode)} faults {_faults(s.faults)} | '
                      f'steer {math.degrees(s.steering_angle):+6.1f} deg '
                      f'(setpoint {math.degrees(s.steering_setpoint):+6.1f}) '
                      f'speed {s.wheel_speed:+.2f} m/s')
        self.get_logger().info(f'{cmd_txt} | {st_txt}')


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # rclpy's own SIGINT handler shuts the context down before we can publish a
    # final stop; take SIGINT (KeyboardInterrupt) and SIGTERM ourselves instead.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    # Install both explicitly: a process started in the background inherits SIGINT
    # as ignored, and Python then leaves it ignored.
    signal.signal(signal.SIGINT, _raise_interrupt)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = JoyDirectNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C (or launch re-sending SIGINT) must not interrupt the
        # final stop or the teardown.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if rclpy.ok():
            try:
                node.publish_stop()
            except Exception:  # noqa: BLE001 - best effort on the way out
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
