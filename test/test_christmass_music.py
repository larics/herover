"""scripts/christmass_music.py: what it makes ffplay do. No ROS, no sound: ffplay is a stub."""
import importlib.util
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parent.parent
SCRIPT = ROOT / 'scripts' / 'christmass_music.py'


def load():
    spec = importlib.util.spec_from_file_location('christmass_music', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('data, seconds', [
    (b'PLAY 5.30', 5.3), (b'STOP', 0.0), (b'STOP\n', 0.0), (b'PLAY', None), (b'PLAY x', None),
    (b'PLAY nan', None), (b'PLAY inf', None), (b'PLAY -1', None), (b'PLAY 0', None), (b'', None),
    (b'\xff\xfe', None), (b'PLAY 5 ; rm', None),
])
def test_parse(data, seconds):
    assert load().parse(data) == seconds


def test_port_is_the_one_the_game_sends_to():
    text = (ROOT / 'herover' / 'joy_roulette.py').read_text()
    assert f"MUSIC_ADDR = ('127.0.0.1', {load().PORT})" in text


@pytest.fixture()
def stub(tmp_path):
    """A fake ffplay that logs its arguments and then runs until it is killed."""
    (tmp_path / 'bin').mkdir()
    ffplay = tmp_path / 'bin' / 'ffplay'
    ffplay.write_text(f'#!/bin/bash\necho "$$ $*" >> "{tmp_path}/log"\nexec sleep 30\n')
    ffplay.chmod(0o755)
    (tmp_path / 'my song.mp3').write_text('')
    return tmp_path


def wait_for(check):
    end = time.monotonic() + 5.0
    while not check():
        assert time.monotonic() < end, 'timed out'
        time.sleep(0.01)


def alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def test_plays_and_stops_when_told(stub):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(('127.0.0.1', 0))
        port = s.getsockname()[1]
    log = stub / 'log'
    music = subprocess.Popen(
        [sys.executable, str(SCRIPT), 'my song.mp3', '--start', '50', '--port', str(port)],
        cwd=stub, env={**os.environ, 'PATH': f'{stub}/bin:{os.environ["PATH"]}'},
        stdout=subprocess.PIPE, text=True)
    try:
        assert 'my song.mp3 from 50 s' in music.stdout.readline()

        def lines():
            return log.read_text().splitlines() if log.exists() else []

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(b'nonsense', ('127.0.0.1', port))
            s.sendto(b'PLAY 5.30', ('127.0.0.1', port))
            wait_for(lambda: len(lines()) == 1)
            pid, args = lines()[0].split(' ', 1)
            assert args.endswith(f'-ss 50.0 -t 5.30 {stub}/my song.mp3')
            s.sendto(b'STOP', ('127.0.0.1', port))
            wait_for(lambda: not alive(int(pid)))
            s.sendto(b'PLAY 5.30', ('127.0.0.1', port))
            wait_for(lambda: len(lines()) == 2)
        pid = int(lines()[1].split()[0])
        music.send_signal(signal.SIGINT)
        assert music.wait(5) == 0
        assert not alive(pid)  # Ctrl-C also ends the song
    finally:
        music.kill()


def test_default_is_the_file_in_sounds(stub):
    sounds = stub / 'sounds'
    sounds.mkdir()
    (sounds / 'r2d2_frying.mp3').write_text('')
    (stub / 'scripts').mkdir()
    (stub / 'scripts' / SCRIPT.name).write_text(SCRIPT.read_text())
    (stub / 'bin' / 'ffplay').write_text(f'#!/bin/bash\necho "$*" > "{stub}/log"\n')
    done = subprocess.run(
        [sys.executable, str(stub / 'scripts' / SCRIPT.name), '--try'], cwd='/',
        env={**os.environ, 'PATH': f'{stub}/bin:{os.environ["PATH"]}'})
    assert done.returncode == 0
    assert (stub / 'log').read_text().strip().endswith(
        f'-ss 0.0 -t 5.00 {sounds}/r2d2_frying.mp3')


def test_missing_song(stub):
    done = subprocess.run(
        [sys.executable, str(SCRIPT), 'nope.mp3'], cwd=stub, capture_output=True, text=True,
        env={**os.environ, 'PATH': f'{stub}/bin:{os.environ["PATH"]}'})
    assert done.returncode != 0 and 'no such file: nope.mp3' in done.stderr
