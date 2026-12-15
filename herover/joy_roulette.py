#!/usr/bin/env python3
"""Gamepad roulette: one Logitech F710 drives all herovers, one at a time.

Which robot it drives changes by itself. Controls (F710, back switch on X)::

    right stick     vx (up = forward), vy (left = strafe left)
    left stick      wz (left = turn CCW)
    LB or RB (hold) turbo
    A               jump to another robot now
    X               who am I: the robot wiggles, the gamepad rumbles its id

Both sticks work at once, so translating while turning drives a curve. There
is no enable button: moving a stick moves a robot. Only after a start, or when
the gamepad was gone, must the sticks be centred once first, also for A and X.

The robots, the order and timing of the jumps and the speeds are in
``config/christmass.yaml`` (parameter ``roulette_config``). The time until
the next jump runs only while a stick is pushed, so a jump always happens
mid-drive. At a jump the old robot gets zeros, the gamepad rumbles as many
times as the new robot's id, and the new robot waits and then speeds up
gently: the sticks are usually not centred at that moment. With ``crazy`` set it
first does a few random moves by itself, sticks ignored.

The robot that has control gets a Twist on ``/<namespace>/cmd_vel`` at
``RATE_HZ`` while it moves, then zeros for ``STOP_REPEAT_S``, then
nothing. The other robots get nothing. Their namespaces come from the bridge's
``robots.yaml`` (parameter ``config_file``).
"""

import math
import os
import random
import signal
import time
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy, JoyFeedback

from herover.cmd_vel_bridge import load_robots

RATE_HZ = 20.0
JOY_TIMEOUT_S = 0.5   # no joy message for this long: the gamepad is gone
STOP_REPEAT_S = 0.5   # zeros are repeated, so a stop does not depend on one message
BUZZ_S = 0.2          # length of one rumble, and of the gap after it
MOVE_S = 0.35         # about the length of one crazy move, and of its reverse
WIGGLE_S = 0.25       # a wiggle's turn from the middle to one side


def _number(v):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0:
        raise ValueError(f'must be a number >= 0, got {v!r}')
    return float(v)


def _index(v):
    if isinstance(v, bool) or not isinstance(v, int) or v < 0:
        raise ValueError(f'must be an integer >= 0, got {v!r}')
    return v


def _button(v):
    return v if v == -1 and not isinstance(v, bool) else _index(v)


def _indices(v):
    if not isinstance(v, list):
        raise ValueError(f'must be a list like [4, 5], got {v!r}')
    return [_index(i) for i in v]


def _bool(v):
    if not isinstance(v, bool):
        raise ValueError(f'must be true or false, got {v!r}')
    return v


def _order(v):
    if v not in ('random', 'linear'):
        raise ValueError(f'must be random or linear, got {v!r}')
    return v


def _robots(v):
    if v == 'all':
        return v
    if not isinstance(v, list) or not v or len(set(map(str, v))) != len(v):
        raise ValueError(f'must be all, or a list of different ids like [1, 3], got {v!r}')
    return [_index(i) for i in v]


# The settings file: each setting's check, which returns the value to use.
SETTINGS = {
    'robots': _robots,
    'switch': {
        'order': _order, 'delay': _number, 'variation': _number,
        'pause': _number, 'ramp': _number, 'rumble': _bool,
        'crazy': _bool, 'crazy_time': _number, 'swap_cooldown': _number,
    },
    'speed': {
        'normal': {'drive': _number, 'turn': _number},
        'turbo': {'drive': _number, 'turn': _number},
    },
    'gamepad': {
        'axis_vx': _index, 'axis_vy': _index, 'axis_wz': _index, 'turbo_buttons': _indices,
        'swap_button': _button, 'who_button': _button,
    },
}


def _check(data, settings, where):
    if not isinstance(data, dict):
        raise ValueError(f'{where}: expected settings, got {data!r}')
    for problem, keys in (('unknown', set(data) - set(settings)),
                          ('missing', set(settings) - set(data))):
        if keys:
            raise ValueError(f'{where}: {problem}: {", ".join(sorted(map(str, keys)))}')
    out = {}
    for key, check in settings.items():
        if isinstance(check, dict):
            out[key] = _check(data[key], check, f'{where}: {key}')
            continue
        try:
            out[key] = check(data[key])
        except ValueError as e:
            raise ValueError(f'{where}: {key} {e}') from None
    return out


def load_settings(path):
    """Read and check ``christmass.yaml``. Returns its settings as nested dicts."""
    with open(path, 'r') as f:
        s = _check(yaml.safe_load(f), SETTINGS, path)
    if s['switch']['variation'] >= s['switch']['delay']:
        raise ValueError(f'{path}: switch: variation must be smaller than delay')
    return s


def select_robots(robots, ids):
    """The robots with these ids, in the order of ``ids``; all of them for ``'all'``."""
    if ids == 'all':
        return robots
    by_id = {r['id']: r for r in robots}
    unknown = [i for i in ids if i not in by_id]
    if unknown:
        raise ValueError(f'robots: no such id in robots.yaml: {unknown}; it has {list(by_id)}')
    return [by_id[i] for i in ids]


def twist_from_joy(axes, buttons, gamepad, speed):
    """``(vx, vy, wz)`` for one Joy message; (0, 0, 0) with the sticks centred.

    Indices outside the message read as a centred axis or a released button.
    """
    def axis(name):
        i = gamepad[name]
        return max(-1.0, min(1.0, axes[i])) if i < len(axes) else 0.0

    turbo = any(i < len(buttons) and buttons[i] for i in gamepad['turbo_buttons'])
    top = speed['turbo' if turbo else 'normal']
    return (axis('axis_vx') * top['drive'], axis('axis_vy') * top['drive'],
            axis('axis_wz') * top['turn'])


def crazy_moves(duration, drive, turn, dt, rng=random):
    """Random moves as one ``(vx, vy, wz)`` per ``dt``, about ``duration`` s in all.

    Slides in a random direction and turns, in alternation, at ``drive`` m/s
    and ``turn`` rad/s. Each is followed by its exact reverse, so the robot
    ends about where it started.
    """
    pairs = max(1, round(duration / (2 * MOVE_S)))
    ticks = round(duration / (2 * pairs) / dt)
    slide = rng.random() < 0.5
    moves = []
    for _ in range(pairs):
        if slide:
            a = rng.uniform(-math.pi, math.pi)
            move = (drive * math.cos(a), drive * math.sin(a), 0.0)
        else:
            move = (0.0, 0.0, rng.choice((-turn, turn)))
        slide = not slide
        moves += [move] * ticks + [tuple(-v for v in move)] * ticks
    return moves


def wiggle_moves(turn, dt):
    """Turn left, right, left, right and back to the middle, one twist per ``dt``."""
    n = round(WIGGLE_S / dt)
    left, right = (0.0, 0.0, turn), (0.0, 0.0, -turn)
    return [left] * n + [right] * 2 * n + [left] * 2 * n + [right] * n


class Roulette:
    """Which of ``count`` robots has control, and how fast it may go now."""

    def __init__(self, count, order, delay, variation, pause, ramp, rng=random):
        self.count, self.order = count, order
        self.delay, self.variation = delay, variation
        self.pause, self.ramp = pause, ramp
        self.rng = rng
        self.current = None    # index of the robot in control; None before the first advance()
        self.since_jump = 0.0  # time since it got control
        self.driven = 0.0      # the part of that with a stick pushed
        self.hold = 0.0        # driven at which it loses control

    def advance(self, dt, driving):
        """Let ``dt`` s pass. True if control just went to a new robot."""
        self.since_jump += dt
        if driving:
            self.driven += dt
        if self.current is not None and (self.count < 2 or self.driven < self.hold):
            return False
        self.jump()
        return True

    def jump(self):
        """Give control to the next robot now. Needs two robots, except the first time."""
        if self.order == 'linear':
            self.current = 0 if self.current is None else (self.current + 1) % self.count
        else:
            self.current = self.rng.choice([i for i in range(self.count) if i != self.current])
        self.since_jump = self.driven = 0.0
        self.hold = self.rng.uniform(self.delay - self.variation, self.delay + self.variation)

    def scale(self):
        """Speed factor: 0 during the pause after a jump, then up to 1."""
        t = self.since_jump - self.pause
        if t < 0.0:
            return 0.0
        return min(1.0, t / self.ramp) if self.ramp > 0.0 else 1.0


class JoyRoulette(Node):
    def __init__(self):
        super().__init__('joy_roulette')

        config = os.path.join(get_package_share_directory('herover'), 'config')
        robots_file = self.declare_parameter(
            'config_file', os.path.join(config, 'robots.yaml')).value
        settings_file = self.declare_parameter(
            'roulette_config', os.path.join(config, 'christmass.yaml')).value
        settings = load_settings(settings_file)
        self.setup(settings, select_robots(load_robots(robots_file)[0], settings['robots']))

        self.pubs = [
            self.create_publisher(Twist, f'/{r["namespace"]}/cmd_vel', 10) for r in self.robots]
        self.feedback_pub = self.create_publisher(JoyFeedback, 'joy/set_feedback', 10)
        self.create_subscription(Joy, 'joy', self.on_joy, 10)
        self.create_timer(self.dt, self.tick)
        s = settings['switch']
        self.get_logger().info(
            f'{s["order"]} order, {s["delay"]} +/- {s["variation"]} s, robots: '
            + ', '.join(r['namespace'] for r in self.robots) + f' ({settings_file})')
        if len(self.robots) < 2:
            self.get_logger().warning('only one robot: control has nowhere to jump')

    def setup(self, settings, robots):
        self.gamepad, self.speed = settings['gamepad'], settings['speed']
        switch = dict(settings['switch'])
        self.rumble = switch.pop('rumble')
        crazy, crazy_time = switch.pop('crazy'), switch.pop('crazy_time')
        self.crazy_time = crazy_time if crazy else None
        self.swap_cooldown = switch.pop('swap_cooldown')
        self.robots = robots
        self.roulette = Roulette(len(robots), **switch)

        self.dt = 1.0 / RATE_HZ
        self.cmd = None        # from the latest joy message; None = not driving
        self.last_joy = None   # time.monotonic() of the latest joy message; None = no gamepad
        self.centred = False   # sticks seen centred since the gamepad appeared
        self.held = None       # buttons held in the latest joy message; None = no gamepad
        self.moves = deque()   # twists the robot does by itself in the coming ticks
        self.cooldown = 0.0    # s until the swap button works again
        self.zeros_left = [0] * len(robots)  # zero Twists still to send, per robot
        self.buzz = deque()    # rumble on/off for the coming ticks
        self.buzzing = False

    def on_joy(self, msg):
        self.last_joy = time.monotonic()
        cmd = twist_from_joy(msg.axes, msg.buttons, self.gamepad, self.speed)
        if not any(cmd):
            self.centred = True
            self.cmd = None
        elif self.centred:
            self.cmd = cmd
        else:
            self.get_logger().warning(
                'centre both sticks to start driving', throttle_duration_sec=2.0)

        held = {i for i, b in enumerate(msg.buttons) if b}
        pressed = held - self.held if self.held is not None else set()
        self.held = held
        if self.centred and self.roulette.current is not None:
            if self.gamepad['swap_button'] in pressed:
                self.swap()
            if self.gamepad['who_button'] in pressed:
                self.who_am_i()

    def swap(self):
        if len(self.robots) < 2:
            return
        if self.cooldown > 0.0:
            self.get_logger().info(f'swap: wait {self.cooldown:.1f} s')
            return
        self.roulette.jump()
        self.take_control(show=True)

    def who_am_i(self):
        if self.moves:  # already moving by itself
            return
        self.moves.extend(wiggle_moves(self.speed['turbo']['turn'], self.dt))
        self.announce()

    def tick(self):
        if self.last_joy is not None and time.monotonic() - self.last_joy >= JOY_TIMEOUT_S:
            self.get_logger().warning(f'no joy messages for {JOY_TIMEOUT_S}s: stopping')
            self.last_joy = self.cmd = self.held = None
            self.centred = False
            self.moves.clear()
        self.cooldown = max(0.0, self.cooldown - self.dt)

        if self.last_joy is None:
            self.get_logger().info('waiting for the gamepad', throttle_duration_sec=10.0)
        elif not self.moves:  # the roulette's clock stands still during those
            first = self.roulette.current is None
            if self.roulette.advance(self.dt, self.cmd is not None):
                self.take_control(show=not first)

        driven = None
        if self.moves or self.cmd is not None:
            driven = self.roulette.current
            if self.moves:
                twist = self.moves.popleft()
            else:
                scale = self.roulette.scale()
                twist = [v * scale for v in self.cmd]
            self.publish(driven, *twist)
            self.zeros_left[driven] = round(STOP_REPEAT_S * RATE_HZ)
        for i, left in enumerate(self.zeros_left):
            if i != driven and left > 0:
                self.publish(i, 0.0, 0.0, 0.0)
                self.zeros_left[i] -= 1
        self.tick_rumble()

    def take_control(self, show):
        """A robot just got control. ``show``: it may do its crazy moves."""
        self.cooldown = self.swap_cooldown
        self.moves.clear()
        if show and self.crazy_time is not None:
            turbo = self.speed['turbo']
            self.moves.extend(
                crazy_moves(self.crazy_time, turbo['drive'], turbo['turn'], self.dt))
        self.announce()
        for r in self.robots:
            topic = f'/{r["namespace"]}/cmd_vel'
            if self.count_publishers(topic) > 1:
                self.get_logger().warning(
                    f'something else publishes {topic} too (joy_teleop? start the stack '
                    'with teleop:=false)')

    def announce(self):
        robot = self.robots[self.roulette.current]
        self.get_logger().info(f'>>> you are now driving {robot["namespace"]} <<<')
        if self.rumble:
            n = round(BUZZ_S * RATE_HZ)
            self.buzz = deque(([True] * n + [False] * n) * robot['id'])

    def tick_rumble(self):
        on = self.buzz.popleft() if self.buzz else False
        if on != self.buzzing:
            self.buzzing = on
            self.feedback_pub.publish(JoyFeedback(
                type=JoyFeedback.TYPE_RUMBLE, id=0, intensity=1.0 if on else 0.0))

    def publish(self, i, vx, vy, wz):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.pubs[i].publish(msg)

    def stop_on_exit(self):
        """Send a few zeros to every robot that may still be moving (Ctrl-C mid-drive)."""
        try:
            for i, left in enumerate(self.zeros_left):
                for _ in range(3 if left else 0):
                    self.publish(i, 0.0, 0.0, 0.0)
        except Exception as e:  # context may already be shut down
            self.get_logger().warning(f'could not send stop on exit: {e}')


def main(args=None):
    # rclpy's own signal handlers close ROS at once, before stop_on_exit() can
    # publish. Without them Ctrl-C, kill and a closed terminal all end spin()
    # with a KeyboardInterrupt while the publishers still work.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signals = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    for s in signals:
        signal.signal(s, signal.default_int_handler)
    node = JoyRoulette()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for s in signals:  # ros2 launch may pass on a second Ctrl-C
            signal.signal(s, signal.SIG_IGN)
        node.stop_on_exit()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
