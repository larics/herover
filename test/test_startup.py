"""startup/: what start.sh and _stack.sh run. Needs bash; ros2 and tmux are stubs."""
import os
from pathlib import Path
import shutil
import subprocess

import pytest
import yaml

STARTUP = Path(__file__).resolve().parent.parent / 'startup'

pytestmark = pytest.mark.skipif(shutil.which('bash') is None, reason='needs bash')

STUBS = {
    # `ros2 pkg prefix --share hero_sim` finds the fake hero_sim; a launch is only logged.
    'ros2': '''
if [ "$1" = pkg ]; then [ -d "$TREE/hero_sim" ] && echo "$TREE/hero_sim"; exit; fi
printf '%s\\n' ros2 "$@" >> "$TREE/log"''',
    'tmux': '[ -e "$TREE/running" ]',  # has-session
    'tmuxinator': '''
{ echo "$@"; echo "$HEROVER_SCENARIO"; echo "$HEROVER_STACK_ARGS"; pwd; } >> "$TREE/log"''',
}


@pytest.fixture()
def tree(tmp_path):
    """A copy of startup/ with a robots.yaml, a fake hero_sim, and stub commands in bin/."""
    shutil.copytree(STARTUP, tmp_path / 'startup')
    for rel in ('config/robots.yaml', 'hero_sim/maps/simple_maze_4x4/simple_maze_4x4.yaml',
                'hero_sim/maps/other/other.yaml', 'hero_sim/maps/trees.bt', 'here/mine.yaml'):
        (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / rel).write_text('robots: []\n')
    stubs = {f'bin/{name}': body for name, body in STUBS.items()}
    stubs['scripts/update_robot_ips.sh'] = 'echo "found" >> "$2"'  # -f FILE
    for rel, body in stubs.items():
        path = tmp_path / rel
        path.parent.mkdir(exist_ok=True)
        path.write_text(f'#!/bin/bash\n{body}\n')
        path.chmod(0o755)
    return tmp_path


def run(tree, script, *args):
    """Run startup/<script> from `tree`. Returns (exit code, logged lines, stderr)."""
    done = subprocess.run(
        ['bash', f'startup/{script}', *args], cwd=tree, capture_output=True, text=True,
        env={'PATH': f'{tree}/bin:{os.environ["PATH"]}', 'TREE': str(tree),
             'TMPDIR': str(tree / 'tmp'), 'HOME': str(tree)})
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
    assert log == ['start -p session.yml', str(tree / 'tmp/herover/herover_stack.yaml'),
                   stack_args, str(tree / 'startup')]
    assert scenario(tree) == {'sim': {'map': str(tree / map_file), 'wall_height': wall_height}}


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
    assert robots.read_text() == 'robots: []\nfound\n'
    assert (tree / 'config' / 'robots.yaml').read_text() == 'robots: []\n'  # not changed


def test_stack_starts_when_robots_are_missing(tree):
    (tree / 'scripts' / 'update_robot_ips.sh').write_text('#!/bin/bash\nexit 1\n')
    code, log, err = run(tree, '_stack.sh')
    assert code == 0 and log[:2] == ['ros2', 'launch'] and 'not every robot was found' in err
