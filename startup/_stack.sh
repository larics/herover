#!/bin/bash
# First pane of session.yml: look the robots up on the WiFi, then launch
# herover.launch.py. To look them up again: Ctrl-C, then run it again.
#
# The bridge gets a copy of config/robots.yaml with the IPs found now, so the
# file in the repo is not changed. A robot that is not found keeps its host
# from that file. Arguments go to the launch file, and a config_file:= there
# is used instead of the copy.
set -e

repo=$(dirname "$(dirname "$(readlink -f "$0")")")
robots=${TMPDIR:-/tmp}/herover/robots.yaml

mkdir -p "$(dirname "$robots")"
cp "$repo/config/robots.yaml" "$robots"
echo "[herover] looking up the robots in $repo/config/robots.yaml"
"$repo/scripts/update_robot_ips.sh" -f "$robots" ||
    echo "[herover] WARNING: not every robot was found, starting anyway" >&2

exec ros2 launch herover herover.launch.py "config_file:=$robots" "$@"
