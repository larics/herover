import math
import random
import time
from pathlib import Path
from unittest.mock import MagicMock

import pytest
import yaml

from herover.cmd_vel_bridge import load_robots
from herover.joy_roulette import (
    STILL, JoyRoulette, Roulette, crazy_moves, load_settings, select_robots, twist_from_joy,
    wiggle_moves)

CONFIG = Path(__file__).parents[1] / 'config'
DT = 0.05
A, X, LB, RB = 0, 2, 4, 5
ROBOTS = [{'id': i, 'namespace': f'herover_{i}'} for i in (1, 2, 3, 4)]


def settings(**switch):
    """Settings independent of what config/christmass.yaml is set to now."""
    return {
        'robots': [1, 2, 3, 4],
        'switch': {'order': 'random', 'delay': 14.0, 'variation': 6.0,
                   'pause': 0.2, 'ramp': 0.0, 'rumble': True, 'crazy': False,
                   'crazy_time': 5.0, 'crazy_reach': 0.25,
                   'swap_cooldown': 5.0, **switch},
        'speed': {'normal': {'drive': 0.10, 'turn': 0.5}, 'turbo': {'drive': 0.17, 'turn': 0.8}},
        'gamepad': {'axis_vx': 4, 'axis_vy': 3, 'axis_wz': 0, 'turbo_buttons': [LB, RB],
                    'swap_button': A, 'who_button': X},
    }


def joy(axes, pressed=()):
    a = [0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0]
    for i, v in axes.items():
        a[i] = v
    return a, [1 if i in pressed else 0 for i in range(11)]


# Settings file

def write(tmp_path, data):
    p = tmp_path / 'christmass.yaml'
    p.write_text(yaml.safe_dump(data))
    return str(p)


def test_repo_settings_are_valid():
    s = load_settings(CONFIG / 'christmass.yaml')
    assert select_robots(load_robots(CONFIG / 'robots.yaml')[0], s['robots'])


def test_whole_numbers_are_fine(tmp_path):
    s = load_settings(write(tmp_path, settings(delay=10, variation=0)))
    assert s['switch']['delay'] == 10.0 and s['switch']['variation'] == 0.0


@pytest.mark.parametrize('section, key, value, msg', [
    ('switch', 'order', 'sideways', 'switch: order must be random or linear'),
    ('switch', 'delay', 'soon', 'switch: delay must be a number'),
    ('switch', 'delay', -1.0, 'switch: delay must be a number >= 0'),
    ('switch', 'variation', 14.0, 'variation must be smaller than delay'),
    ('switch', 'rumble', 3, 'rumble must be true or false'),
    ('switch', 'crazy', 'very', 'crazy must be true or false'),
    ('switch', 'dellay', 3.0, 'switch: unknown: dellay'),
    ('speed', 'turbo', {'drive': 0.1}, 'speed: turbo: missing: turn'),
    ('speed', 'normal', None, 'speed: normal: expected settings'),
    ('gamepad', 'axis_vx', -1, 'axis_vx must be an integer'),
    ('gamepad', 'who_button', -2, 'who_button must be an integer'),
    ('gamepad', 'turbo_buttons', 4, 'turbo_buttons must be a list'),
])
def test_bad_settings(tmp_path, section, key, value, msg):
    data = settings()
    data[section][key] = value
    with pytest.raises(ValueError, match=msg):
        load_settings(write(tmp_path, data))


@pytest.mark.parametrize('robots', [[], [1, 1], 'some', ['herover_1'], 2])
def test_bad_robots(tmp_path, robots):
    with pytest.raises(ValueError, match='robots must be'):
        load_settings(write(tmp_path, dict(settings(), robots=robots)))


def test_select_robots_keeps_the_given_order():
    assert select_robots(ROBOTS, 'all') == ROBOTS
    assert select_robots(ROBOTS, [3, 1]) == [ROBOTS[2], ROBOTS[0]]
    with pytest.raises(ValueError, match='9'):
        select_robots(ROBOTS, [1, 9])


# Sticks

@pytest.mark.parametrize('axes, pressed, expected', [
    ({}, (), (0.0, 0.0, 0.0)),
    ({4: 1.0}, (), (0.10, 0.0, 0.0)),            # right stick up: forward
    ({3: 1.0}, (), (0.0, 0.10, 0.0)),            # right stick left: strafe left
    ({0: 1.0}, (), (0.0, 0.0, 0.5)),             # left stick left: turn CCW
    ({1: 1.0}, (), (0.0, 0.0, 0.0)),             # left stick up: unused
    ({4: 1.0, 0: -0.5}, (), (0.10, 0.0, -0.25)),  # both: a curve
    ({4: 1.0, 0: 1.0}, (LB,), (0.17, 0.0, 0.8)),
    ({4: 1.0, 0: 1.0}, (RB,), (0.17, 0.0, 0.8)),
    ({4: 1.0, 0: 1.0}, (LB, RB), (0.17, 0.0, 0.8)),
    ({4: 5.0}, (), (0.10, 0.0, 0.0)),            # clamped
])
def test_sticks(axes, pressed, expected):
    s = settings()
    assert twist_from_joy(*joy(axes, pressed), s['gamepad'], s['speed']) == pytest.approx(expected)


def test_short_message():
    s = settings()
    assert twist_from_joy([1.0], [], s['gamepad'], s['speed']) == pytest.approx((0, 0, 0.5))


# Jumps

def roulette(count=4, order='random', delay=14.0, variation=6.0, pause=0.0, ramp=0.0):
    return Roulette(count, order, delay, variation, pause, ramp, rng=random.Random(1))


def jumps(r, n):
    """The robot in control and for how long, for ``n`` jumps of steady driving."""
    out, held = [], 0.0
    while len(out) < n:
        robot = r.current
        held += DT
        if r.advance(DT, True):
            out.append((robot, held))
            held = 0.0
    return out


def test_random_order_and_timing():
    r = roulette()
    r.advance(DT, False)
    out = jumps(r, 500)
    robots, times = zip(*out)
    assert set(robots) == {0, 1, 2, 3}
    assert all(a != b for a, b in zip(robots, robots[1:]))
    assert 8.0 - 1e-6 <= min(times) < 8.5 and 19.5 < max(times) <= 20.0 + 2 * DT


def test_linear_order_with_fixed_delay():
    r = roulette(order='linear', delay=2.0, variation=0.0)
    r.advance(DT, False)
    robots, times = zip(*jumps(r, 9))
    assert robots == (0, 1, 2, 3, 0, 1, 2, 3, 0)
    assert times == pytest.approx([2.0] * 9, abs=1.01 * DT)


def test_no_jump_while_not_driving():
    r = roulette(delay=1.0, variation=0.0)
    assert r.advance(DT, False)  # the first robot
    assert not any(r.advance(DT, False) for _ in range(1000))


def test_one_robot_keeps_control():
    for order in ('random', 'linear'):
        r = roulette(count=1, order=order, delay=1.0, variation=0.0)
        assert r.advance(DT, True)
        assert not any(r.advance(DT, True) for _ in range(1000))
        assert r.current == 0


def test_new_robot_waits_then_ramps_up():
    r = roulette(pause=0.5, ramp=1.0)
    r.advance(DT, False)
    assert r.scale() == 0.0
    r.advance(0.4, True)
    assert r.scale() == 0.0
    r.advance(0.6, False)  # also passes with the sticks centred
    assert r.scale() == pytest.approx(0.5)
    r.advance(1.0, True)
    assert r.scale() == 1.0


# Node

class OfflineRoulette(JoyRoulette):
    """The node's logic alone: no ROS node, publishers record what they get."""

    def __init__(self, robots=ROBOTS, centre=True, **switch):
        self.setup(settings(**switch), robots)
        self.pubs = [MagicMock() for _ in robots]
        self.feedback_pub = MagicMock()
        self.music_sock.close()
        self.music_sock = MagicMock()
        self.log = MagicMock()
        if centre:
            self.sticks({})

    def get_logger(self):
        return self.log

    def count_publishers(self, topic):
        return 1

    def sticks(self, axes, pressed=()):
        a, b = joy(axes, pressed)
        self.on_joy(MagicMock(axes=a, buttons=b))

    def take(self):
        """One tick with a live gamepad: {robot index: (vx, vy, wz)} published."""
        if self.last_joy is not None:
            self.last_joy = time.monotonic()
        return self.take_quiet()

    def take_quiet(self):
        for p in self.pubs:
            p.reset_mock()
        self.tick()
        out = {}
        for i, p in enumerate(self.pubs):
            for call in p.publish.call_args_list:
                m = call.args[0]
                out[i] = (m.linear.x, m.linear.y, m.angular.z)
        return out

    def music_sent(self):
        return [c.args[0] for c in self.music_sock.sendto.call_args_list]

    def rumbles(self):
        return [c.args[0].intensity for c in self.feedback_pub.publish.call_args_list]


ZERO = (0.0, 0.0, 0.0)
PUSH = {4: 1.0, 0: 1.0}
CURVE = pytest.approx((0.10, 0.0, 0.5))


def test_drives_without_any_button_and_is_silent_when_centred():
    node = OfflineRoulette()
    assert all(node.take() == {} for _ in range(100))
    robot = node.roulette.current
    node.sticks(PUSH)
    assert node.take() == {robot: CURVE}
    node.sticks({})
    assert [node.take() for _ in range(11)] == [{robot: ZERO}] * 10 + [{}]


def test_stick_pushed_at_start_moves_nothing_until_centred():
    node = OfflineRoulette(centre=False)
    for _ in range(20):
        node.sticks(PUSH)
        assert node.take() == {}
    node.sticks({})
    node.sticks(PUSH)
    assert node.take() == {node.roulette.current: CURVE}


def test_lost_gamepad_stops_and_must_be_centred_again():
    node = OfflineRoulette()
    node.sticks(PUSH)
    for _ in range(10):
        node.take()
    robot = node.roulette.current
    node.last_joy -= 1.0
    assert node.take_quiet() == {robot: ZERO}
    node.sticks(PUSH)
    assert node.take() == {robot: ZERO}
    node.sticks({})
    node.sticks(PUSH)
    assert node.take() == {robot: CURVE}


def test_jump_stops_the_old_robot_and_only_one_moves():
    node = OfflineRoulette(delay=1.0, variation=0.0)
    node.sticks(PUSH)
    jumped = 0
    for _ in range(400):
        before = node.roulette.current
        out = node.take()
        now = node.roulette.current
        assert [i for i, v in out.items() if v != ZERO] in ([], [now])
        if before is not None and now != before:
            jumped += 1
            assert out[before] == ZERO and out[now] == ZERO
            zeros = [node.take() for _ in range(9)]
            assert all(z[before] == ZERO for z in zeros)  # 10 zeros in all
            assert zeros[-1][now] == CURVE                # past the pause
            assert before not in node.take()
    assert jumped > 5


@pytest.mark.parametrize('rumble, expected', [(True, [1.0, 0.0]), (False, [])])
def test_one_buzz_whichever_robot_gets_control(rumble, expected):
    for robot in ROBOTS:
        node = OfflineRoulette([robot], rumble=rumble)
        run(node, 100)
        assert node.rumbles() == expected


def test_exit_stops_robots_that_may_move():
    node = OfflineRoulette()
    node.sticks(PUSH)
    node.take()
    for p in node.pubs:
        p.reset_mock()
    node.stop_on_exit()
    sent = [p.publish.call_count for p in node.pubs]
    assert sorted(sent) == [0, 0, 0, 3] and sent[node.roulette.current] == 3


# Buttons and the robot's own moves

def end_pose(moves):
    """Where a robot ends that starts at (0, 0, 0) and does these body twists.

    As driven: the firmware scales a twist down when a wheel would pass 0.186 m/s.
    """
    x = y = yaw = 0.0
    for vx, vy, wz in moves:
        scale = min(1.0, 0.186 / max(1e-9, abs(vx) + abs(vy) + 0.161 * abs(wz)))
        vx, vy, wz = vx * scale, vy * scale, wz * scale
        mid = yaw + wz * DT / 2
        x += (vx * math.cos(mid) - vy * math.sin(mid)) * DT
        y += (vx * math.sin(mid) + vy * math.cos(mid)) * DT
        yaw += wz * DT
    return x, y, yaw


def run(node, ticks):
    return [node.take() for _ in range(ticks)]


@pytest.mark.parametrize('drive', [0.10, 0.17, 0.4])  # 0.4: more than the robots can do
@pytest.mark.parametrize('duration', [0.0, 0.5, 2.0, 5.0, 10.0])
@pytest.mark.parametrize('reach', [0.1, 0.25, 0.6])
def test_crazy_moves_stay_within_reach_and_end_where_they_started(reach, duration, drive):
    for seed in range(40):
        moves = crazy_moves(duration, drive, 0.8, reach, DT, random.Random(seed))
        assert len(moves) == round(duration / DT)
        assert end_pose(moves) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
        assert all(math.hypot(*end_pose(moves[:i])[:2]) <= reach + 1e-9
                   for i in range(len(moves)))
        assert all(math.hypot(vx, vy) <= drive + 1e-9 and abs(wz) <= 0.8 for vx, vy, wz in moves)


@pytest.mark.parametrize('drive, reach', [(0.0, 0.25), (0.17, 0.0)])
def test_crazy_moves_without_sliding(drive, reach):
    for seed in range(40):
        moves = crazy_moves(5.0, drive, 0.8, reach, DT, random.Random(seed))
        assert all(math.hypot(*end_pose(moves[:i])[:2]) < 0.02 for i in range(len(moves)))


def test_crazy_moves_are_mostly_slides():
    moves = [m for seed in range(40)
             for m in crazy_moves(5.0, 0.17, 0.8, 0.25, DT, random.Random(seed))]
    assert sum(bool(vx or vy) for vx, vy, _ in moves) / len(moves) > 0.65


def test_crazy_robots_are_busy_and_not_in_sync():
    def switches(moves):  # the moments a robot changes what it does
        return {i for i in range(1, len(moves)) if moves[i] != moves[i - 1]}

    same = total = still = 0
    for seed in range(40):
        rng = random.Random(seed)
        a, b = (crazy_moves(5.0, 0.17, 0.8, 0.25, DT, rng) for _ in range(2))
        still += sum(t == STILL for t in a)
        same += len(switches(a) & switches(b))
        total += len(switches(a))
    assert total / 40 > 10  # something new about every 0.5 s
    assert still / (40 * len(a)) < 0.15
    assert same / total < 0.4  # independent: they only coincide by chance


def test_wiggle_turns_both_ways_and_ends_in_the_middle():
    moves = wiggle_moves(0.8, DT)
    yaws = [end_pose(moves[:i])[2] for i in range(len(moves) + 1)]
    assert yaws[-1] == pytest.approx(0.0, abs=1e-9)
    assert max(yaws) == pytest.approx(0.2) and min(yaws) == pytest.approx(-0.2)


def test_all_robots_go_crazy_at_a_jump_and_nothing_tells_which_is_next():
    node = OfflineRoulette(delay=1.0, variation=0.0, crazy=True)
    assert run(node, 20) == [{}] * 20  # no show for the first robot
    first = node.roulette.current
    node.sticks(PUSH)
    while node.roulette.current == first:
        out = node.take()
    new = node.roulette.current
    show = [out] + run(node, len(node.show))
    assert len(show) * DT == pytest.approx(0.3 + 5.0 + 0.3, abs=0.15)
    assert all(set(o) == {0, 1, 2, 3} for o in show)  # every robot, all the time
    assert all(set(o.values()) == {ZERO} for o in show[:6] + show[-6:])
    for i in range(4):
        assert end_pose([o[i] for o in show]) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
        assert any(o[i] != ZERO for o in show)
    # After it only the sticks move a robot: the new one, after its pause.
    after = run(node, 10)
    assert all(v == ZERO for o in after[:3] for v in o.values())
    assert after[-1][new] == CURVE
    assert all(v == ZERO for o in after for i, v in o.items() if i != new)
    said = ' '.join(str(c) for c in node.log.method_calls)
    assert 'go!' in said and not any(r['namespace'] in said for r in ROBOTS)


def test_drum_roll_then_one_buzz():
    for seed in range(4):  # whichever robot is next
        node = OfflineRoulette(crazy=True, swap_cooldown=0.0)
        node.roulette.rng = random.Random(seed)
        run(node, 20)
        node.feedback_pub.reset_mock()
        node.sticks({}, pressed=(A,))
        run(node, 200)
        rumbles = node.rumbles()
        assert rumbles[-2:] == [1.0, 0.0] and rumbles.count(1.0) == 1
        assert set(rumbles[:-2]) == {0.4, 0.0}


def test_music_plays_until_the_robots_freeze():
    node = OfflineRoulette(crazy=True, swap_cooldown=0.0)
    run(node, 20)
    assert node.music_sent() == []
    node.sticks({}, pressed=(A,))
    assert node.music_sent() == [b'PLAY 5.30']
    while len(node.music_sent()) < 2:
        node.take()
    assert node.music_sent()[1] == b'STOP' and len(node.show) == 5  # the last freeze, 1 of 6 done
    run(node, 100)
    assert len(node.music_sent()) == 2


def test_no_music_without_a_show():
    node = OfflineRoulette(crazy=False, swap_cooldown=0.0)
    run(node, 20)
    node.sticks({}, pressed=(A,))
    run(node, 20)
    node.stop_on_exit()
    assert node.music_sent() == []


@pytest.mark.parametrize('how', ['exit', 'gamepad lost'])
def test_music_stops_when_the_show_is_cut_short(how):
    node = OfflineRoulette(crazy=True, swap_cooldown=0.0)
    run(node, 20)
    node.sticks({}, pressed=(A,))
    run(node, 20)
    if how == 'exit':
        node.stop_on_exit()
    else:
        node.last_joy -= 1.0
        node.take_quiet()
    assert node.music_sent()[1:] == [b'STOP']


def test_buttons_wait_until_the_show_is_over():
    node = OfflineRoulette(order='linear', crazy=True, swap_cooldown=0.0)
    node.take()
    node.sticks({}, pressed=(A,))
    run(node, 20)
    left = len(node.show)
    for button in (A, X):
        node.sticks({})
        node.sticks({}, pressed=(button,))
    assert node.roulette.current == 1 and len(node.show) == left


def test_swap_button_jumps_once_per_press_and_has_a_cooldown():
    node = OfflineRoulette(order='linear')
    node.take()
    node.cooldown = 0.0
    for _ in range(40):  # held down: one press
        node.sticks({}, pressed=(A,))
        node.take()
    assert node.roulette.current == 1
    node.sticks({})
    node.sticks({}, pressed=(A,))
    assert node.roulette.current == 1  # 2 s after the jump
    node.sticks({})
    run(node, 70)
    node.sticks({}, pressed=(A,))
    assert node.roulette.current == 2


def test_swap_while_driving_stops_the_old_robot():
    node = OfflineRoulette(order='linear', swap_cooldown=0.0)
    node.sticks(PUSH)
    run(node, 10)
    node.sticks(PUSH, pressed=(A,))
    assert node.take() == {0: ZERO, 1: ZERO}
    assert run(node, 10)[-1] == {1: CURVE}


def test_swap_with_one_robot_does_nothing():
    node = OfflineRoulette([ROBOTS[0]], swap_cooldown=0.0)
    node.take()
    node.sticks({}, pressed=(A,))
    assert run(node, 10) == [{}] * 10 and node.roulette.current == 0


def test_who_button_gives_the_robot_away():
    node = OfflineRoulette([ROBOTS[2]])
    run(node, 60)
    node.feedback_pub.reset_mock()
    node.sticks({}, pressed=(X,))
    out = run(node, 60)
    assert [o[0] for o in out[:30]] == wiggle_moves(0.8, DT)
    assert out[30:] == [{0: ZERO}] * 10 + [{}] * 20
    assert node.rumbles() == [1.0, 0.0] * 3


def test_buttons_can_be_switched_off():
    node = OfflineRoulette(swap_cooldown=0.0)
    node.gamepad.update(swap_button=-1, who_button=-1)
    node.take()
    robot = node.roulette.current
    node.sticks({}, pressed=range(11))
    assert node.take() == {} and node.roulette.current == robot


def test_buttons_do_nothing_until_the_sticks_were_centred():
    node = OfflineRoulette(centre=False, swap_cooldown=0.0)
    node.sticks(PUSH)
    node.take()
    robot = node.roulette.current
    node.sticks(PUSH, pressed=(A, X))
    assert node.take() == {} and node.roulette.current == robot


def test_lost_gamepad_ends_the_show():
    node = OfflineRoulette(swap_cooldown=0.0, crazy=True)
    node.take()
    node.sticks({}, pressed=(A,))
    run(node, 5)
    node.last_joy -= 1.0
    assert node.take_quiet() == {i: ZERO for i in range(4)}
    assert not node.show
