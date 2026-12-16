#!/usr/bin/env python3
"""Play a sound while the robots go crazy (gamepad roulette).

Run it on the laptop, next to the game. It needs ffplay (ffmpeg), not ROS::

    python3 scripts/christmass_music.py                # sounds/r2d2_frying.mp3
    python3 scripts/christmass_music.py --try          # hear 5 s of it now
    python3 scripts/christmass_music.py ~/Music/song.mp3 --start 50   # another one, from 50 s

joy_roulette says when, as UDP to 127.0.0.1: ``PLAY <seconds>`` when the
robots start, ``STOP`` when they freeze. A container reaches the laptop that
way only with --network host. Every show plays it from --start again.
"""

import argparse
import math
import os
import shutil
import socket
import subprocess
import sys

PORT = 5006   # MUSIC_ADDR in herover/joy_roulette.py
SOUND = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'sounds', 'r2d2_frying.mp3')


def parse(data):
    """Seconds to play for ``PLAY <seconds>``, 0 for ``STOP``, None for anything else."""
    words = data.decode('ascii', 'replace').split()
    if words == ['STOP']:
        return 0.0
    if len(words) == 2 and words[0] == 'PLAY':
        try:
            seconds = float(words[1])
        except ValueError:
            return None
        return seconds if math.isfinite(seconds) and seconds > 0.0 else None
    return None


class Player:
    def __init__(self, song, start, volume):
        self.song, self.start, self.volume = song, start, volume
        self.process = None

    def play(self, seconds):
        """Play ``seconds`` of the song. It ends by itself, should no STOP come."""
        self.stop()
        self.process = subprocess.Popen(
            ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'error', '-volume', str(self.volume),
             '-ss', str(self.start), '-t', f'{seconds:.2f}', self.song], stdin=subprocess.DEVNULL)

    def stop(self):
        if self.process is not None:
            self.process.kill()   # at once: the robots freeze now
            self.process.wait()
            self.process = None


def main():
    parser = argparse.ArgumentParser(
        description='Play a sound while the robots go crazy. Run it on the laptop.')
    parser.add_argument('song', nargs='?', default=SOUND,
                        help='any audio file ffplay can play (default sounds/r2d2_frying.mp3)')
    parser.add_argument('--start', type=float, default=0.0, metavar='S',
                        help='where in the file every show starts, in s (default 0)')
    parser.add_argument('--volume', type=int, default=100, metavar='0-100')
    parser.add_argument('--try', action='store_true', dest='preview',
                        help='play 5 s now and exit')
    parser.add_argument('--port', type=int, default=PORT)
    args = parser.parse_args()
    if shutil.which('ffplay') is None:
        sys.exit('ffplay not found: it comes with ffmpeg')
    if not os.path.isfile(args.song):
        sys.exit(f'no such file: {args.song}')

    player = Player(os.path.abspath(args.song), args.start, args.volume)
    try:
        if args.preview:
            player.play(5.0)
            return player.process.wait()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(('127.0.0.1', args.port))
        except OSError as e:
            sys.exit(f'port {args.port}: {e}. Is this script running already?')
        print(f'waiting for the robots to go crazy ({os.path.basename(args.song)} '
              f'from {args.start:g} s)', flush=True)
        while True:
            seconds = parse(sock.recv(100))
            if seconds:
                player.play(seconds)
            elif seconds == 0.0:
                player.stop()
    except KeyboardInterrupt:
        return 0
    finally:
        player.stop()


if __name__ == '__main__':
    sys.exit(main())
