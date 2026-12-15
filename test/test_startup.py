"""startup/: what start.sh and _stack.sh run. Needs bash; ros2 and tmux are stubs."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest
import yaml

STARTUP = Path(__file__).resolve().parent.parent / 'startup'

pytestmark = pytest.mark.skipif(shutil.which('bash') is None, reason='needs bash')

ROBOTS = 'map:\n  name: simple_maze_4x4\n  wall_height: 0.1\nrobots: []\n'

STUBS = {
    # `ros2 pkg prefix` finds the fake hero_sim, and herover at the path in the file
    # herover_prefix; a launch is only logged.
    'ros2': '''
if [ "$1" = pkg ]; then
    case "${@: -1}" in
        hero_sim) [ -d "$TREE/hero_sim" ] && echo "$TREE/hero_sim" ;;
        herover) [ -f "$TREE/herover_prefix" ] && cat "$TREE/herover_prefix" ;;
    esac
    exit
fi
printf '%s\\n' ros2 "$@" >> "$TREE/log"''',
    'tmux': '[ -e "$TREE/running" ]',  # has-session
    'tmuxinator': '''
{ echo "$@"; echo "$HEROVER_SETUP"; echo "$HEROVER_SCENARIO"; echo "$HEROVER_STACK_ARGS"; \
  echo "$HEROVER_RVIZ"; pwd; } >> "$TREE/log"''',
}


@pytest.fixture()
def tree(tmp_path):
    """A copy of startup/ with a robots.yaml, a fake hero_sim and workspace, and stub commands
    in bin/."""
    shutil.copytree(STARTUP, tmp_path / 'startup')
    (tmp_path / 'ws/install/herover').mkdir(parents=True)  # colcon's default, isolated install
    (tmp_path / 'herover_prefix').write_text(str(tmp_path / 'ws/install/herover'))
    for rel in ('ws/install/setup.bash',
                'hero_sim/maps/simple_maze_4x4/simple_maze_4x4.yaml',
                'hero_sim/maps/other/other.yaml', 'hero_sim/maps/trees.bt', 'here/mine.yaml'):
        (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / rel).write_text('image: map.png\n')
    set_robots(tmp_path, ROBOTS)
    stubs = {f'bin/{name}': body for name, body in STUBS.items()}
    stubs['scripts/update_robot_ips.sh'] = 'echo "found" >> "$2"'  # -f FILE
    for rel, body in stubs.items():
        path = tmp_path / rel
        path.parent.mkdir(exist_ok=True)
        path.write_text(f'#!/bin/bash\n{body}\n')
        path.chmod(0o755)
    return tmp_path


def set_robots(tree, text):
    (tree / 'config').mkdir(exist_ok=True)
    (tree / 'config' / 'robots.yaml').write_text(text)


def run(tree, script, *args):
    """Run startup/<script> from `tree`. Returns (exit code, logged lines, stderr)."""
    # start.sh reads robots.yaml with python3 and PyYAML: the python running the tests.
    path = f'{tree}/bin:{Path(sys.executable).parent}:{os.environ["PATH"]}'
    done = subprocess.run(
        ['bash', f'startup/{script}', *args], cwd=tree, capture_output=True, text=True,
        env={'PATH': path, 'TREE': str(tree), 'TMPDIR': str(tree / 'tmp'), 'HOME': str(tree)})
    log = tree / 'log'
    return done.returncode, log.read_text().splitlines() if log.exists() else [], done.stderr


def scenario(tree):
    return yaml.safe_load((tree / 'tmp' / 'herover' / 'herover_stack.yaml').read_text())


@pytest.mark.parametrize('args, map_file, wall_height, stack_args', [
    ([], 'hero_sim/maps/simple_maze_4x4/simple_maze_4x4.yaml', 0.1, ''),
    (['other', 'wall_height:=0.5'], 'hero_sim/maps/other/other.yaml', 0.5, ''),
    (['here/mine.yaml'], 'here/mine.yaml', 0.1, ''),
    (['teleop:=false', 'other', 'namespace:=herover_2'], 'hero_sim/maps/other/other.yaml', 0.1,
     "'teleop:=false' 'namespace:=herover_2'"),
])
def test_start(tree, args, map_file, wall_height, stack_args):
    code, log, err = run(tree, 'start.sh', *args)
    assert code == 0, err
    assert log == ['start -p session.yml', str(tree / 'ws/install/setup.bash'),
                   str(tree / 'tmp/herover/herover_stack.yaml'),
                   stack_args, str(tree / 'hero_sim/config/sim.rviz'), str(tree / 'startup')]
    assert scenario(tree) == {'sim': {'map': str(tree / map_file), 'wall_height': wall_height}}


@pytest.mark.parametrize('robots, args, map_file, wall_height', [
    ('map:\n  name: other\n  wall_height: 0.3\n', [], 'hero_sim/maps/other/other.yaml', 0.3),
    ('map:\n  name: other\n', [], 'hero_sim/maps/other/other.yaml', 0.1),
    ('map:\n  name: ../here/mine.yaml\n', [], 'here/mine.yaml', 0.1),  # next to robots.yaml
    ('map:\n  name: other\n  wall_height: 0.3\n', ['simple_maze_4x4', 'wall_height:=1'],
     'hero_sim/maps/simple_maze_4x4/simple_maze_4x4.yaml', 1),
    ('robots: []\n', ['other'], 'hero_sim/maps/other/other.yaml', 0.1),
])
def test_start_map_from_robots_yaml(tree, robots, args, map_file, wall_height):
    set_robots(tree, robots)
    code, log, err = run(tree, 'start.sh', *args)
    assert code == 0, err
    assert scenario(tree) == {'sim': {'map': str(tree / map_file), 'wall_height': wall_height}}


@pytest.mark.parametrize('robots, message', [
    ('robots: []\n', 'no map'),
    ('map: other\n', 'map: must have name:'),
    ('map:\n  name: other\n  wall_height: high\n', 'wall_height: must be a height'),
    ('map:\n  name: nope\n', 'image map not found: '),
    ('map: [\n', 'cannot read'),
])
def test_start_robots_yaml_errors(tree, robots, message):
    set_robots(tree, robots)
    code, log, err = run(tree, 'start.sh')
    assert code != 0 and message in err and log == []


def test_start_says_the_map_is_from_robots_yaml(tree):
    set_robots(tree, 'map:\n  name: nope\n')
    err = run(tree, 'start.sh')[2]
    assert f'(map: in {tree}/config/robots.yaml)' in err


@pytest.mark.parametrize('args, message', [
    (['nope'], 'image map not found'),
    (['trees'], 'image map not found'),  # an octomap .bt, not an image map
    (['no/such.yaml'], 'image map not found: no/such.yaml'),
    (['other', 'simple_maze_4x4'], 'more than one map'),
])
def test_start_errors(tree, args, message):
    code, log, err = run(tree, 'start.sh', *args)
    assert code != 0 and message in err and log == []


def test_start_lists_the_image_maps(tree):
    err = run(tree, 'start.sh', 'nope')[2]
    assert err.splitlines()[1:] == ['  other', '  simple_maze_4x4']


def test_start_needs_hero_sim(tree):
    shutil.rmtree(tree / 'hero_sim')
    code, log, err = run(tree, 'start.sh')
    assert code != 0 and 'hero_sim not found' in err and log == []


def test_start_finds_a_merged_install(tree):
    (tree / 'herover_prefix').write_text(str(tree / 'ws/install'))  # colcon --merge-install
    code, log, err = run(tree, 'start.sh')
    assert code == 0, err
    assert log[1] == str(tree / 'ws/install/setup.bash')


@pytest.mark.parametrize('remove, message', [
    ('herover_prefix', 'herover not found'),
    ('ws/install/setup.bash', 'no setup.bash in or next to'),
])
def test_start_needs_the_workspace(tree, remove, message):
    (tree / remove).unlink()
    code, log, err = run(tree, 'start.sh')
    assert code != 0 and message in err and log == []


def test_session_sources_the_workspace():
    session = yaml.safe_load((STARTUP / 'session.yml').read_text())
    assert session['pre_window'] == 'source "<%= ENV["HEROVER_SETUP"] %>"'


def test_start_refuses_when_running(tree):
    (tree / 'running').touch()
    code, log, err = run(tree, 'start.sh')
    assert code != 0 and 'already running' in err and log == []


def test_stack_looks_up_a_copy_of_robots_yaml(tree):
    code, log, err = run(tree, '_stack.sh', 'teleop:=false')
    robots = tree / 'tmp' / 'herover' / 'robots.yaml'
    assert code == 0, err
    assert log == ['ros2', 'launch', 'herover', 'herover.launch.py',
                   f'config_file:={robots}', 'teleop:=false']
    assert robots.read_text() == ROBOTS + 'found\n'
    assert (tree / 'config' / 'robots.yaml').read_text() == ROBOTS  # not changed


def test_stack_starts_when_robots_are_missing(tree):
    (tree / 'scripts' / 'update_robot_ips.sh').write_text('#!/bin/bash\nexit 1\n')
    code, log, err = run(tree, '_stack.sh')
    assert code == 0 and log[:2] == ['ros2', 'launch'] and 'not every robot was found' in err


@pytest.mark.parametrize('args, joy_args, stack_args', [
    ([], '', "'teleop:=false' 'mocap:=false'"),
    (['joy_dev:=1', 'mocap:=true'], "'joy_dev:=1'",
     "'teleop:=false' 'mocap:=false' 'mocap:=true'"),
])
def test_christmass(tree, args, joy_args, stack_args):
    shutil.rmtree(tree / 'hero_sim')  # not needed
    (tree / 'bin' / 'tmuxinator').write_text(
        '#!/bin/bash\nprintf "%s\\n" "$*" "$HEROVER_SETUP" "$HEROVER_JOY_ARGS" '
        '"$HEROVER_STACK_ARGS" "$PWD" >> "$TREE/log"\n')
    code, log, err = run(tree, 'start_christmass.sh', *args)
    assert code == 0, err
    assert log == ['start -p christmass_session.yml', str(tree / 'ws/install/setup.bash'),
                   joy_args, stack_args, str(tree / 'startup')]


@pytest.mark.parametrize('args, message', [
    (['teleop:=true'], 'same gamepad'),
    (['other'], 'not a name:=value argument: other'),
])
def test_christmass_errors(tree, args, message):
    code, log, err = run(tree, 'start_christmass.sh', *args)
    assert code != 0 and message in err and log == []


def test_christmass_needs_the_workspace(tree):
    (tree / 'herover_prefix').unlink()
    code, log, err = run(tree, 'start_christmass.sh')
    assert code != 0 and 'herover not found' in err and log == []


def test_christmass_and_start_exclude_each_other(tree):
    # Both check for the same session name, so it must be what both layouts use.
    names = {yaml.safe_load((STARTUP / f).read_text())['name']
             for f in ('session.yml', 'christmass_session.yml')}
    assert names == {'herover'}
    (tree / 'running').touch()
    code, log, err = run(tree, 'start_christmass.sh')
    assert code != 0 and 'already running' in err and log == []
