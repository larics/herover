#!/bin/bash
# Start the herover tmux session (layout in session.yml): the drive stack for
# every robot in config/robots.yaml (cmd_vel bridge, pose_filter, gamepad), the
# octomap and /map of the map set there (map: name, wall_height), and RViz with
# hero_sim's config/sim.rviz.
#
#   bash start.sh                               # the map in config/robots.yaml
#   bash start.sh hard_maze_4x4                 # another of hero_sim's image maps, this run only
#   bash start.sh path/to/my_map.yaml           # any map .yaml (relative to where you run this)
#   bash start.sh teleop:=false                 # name:=value goes to herover.launch.py, except
#   bash start.sh random_4x4 wall_height:=0.5   # ... wall_height, the map's walls in m
#
# hero_sim must be built in the same workspace: its maps, octomap.launch.py and
# sim.rviz are used as they are (its simulator is not started). Run this with
# the workspace sourced; every pane sources its install/setup.bash again.
#
# The bridge sends every cmd_vel to the robots: put them on blocks or give
# them room first. Stop it with: tmux kill-session -t herover
set -e

repo=$(dirname "$(dirname "$(readlink -f "$0")")")
config=$repo/config/robots.yaml

map='' wall_height='' stack_args=()
for arg; do
    case "$arg" in
        wall_height:=*) wall_height=${arg#*:=} ;;
        *:=*) stack_args+=("$arg") ;;
        *)
            if [ -n "$map" ]; then
                echo "[herover] ERROR: more than one map: $map and $arg" >&2
                exit 2
            fi
            map=$arg ;;
    esac
done

# The map: section of robots.yaml as two lines, name and wall_height (either
# empty when not set). A path in name is made relative to robots.yaml's folder.
map_config=$(python3 - "$config" <<'PY'
import os
import sys

import yaml

path = sys.argv[1]
try:
    with open(path) as f:
        data = yaml.safe_load(f) or {}
except (OSError, yaml.YAMLError) as e:
    sys.exit(f'[herover] ERROR: cannot read {path}: {e}')
section = data.get('map') if isinstance(data, dict) else None
if section is None:
    section = {}
if not isinstance(section, dict):
    sys.exit(f'[herover] ERROR: {path}: map: must have name: and wall_height: under it')
name = section.get('name') or ''
if not isinstance(name, str):
    sys.exit(f'[herover] ERROR: {path}: map: name: must be a map name or path, got {name!r}')
if '/' in name:
    name = os.path.join(os.path.dirname(path), name)
height = section.get('wall_height')
if height is None:
    height = ''
elif isinstance(height, bool) or not isinstance(height, (int, float)) or height <= 0:
    sys.exit(f'[herover] ERROR: {path}: map: wall_height: must be a height in m, got {height!r}')
print(name)
print(height)
PY
)
mapfile -t map_config <<< "$map_config"
config_map=${map_config[0]} config_wall_height=${map_config[1]:-}

map_from=''
if [ -z "$map" ]; then
    map=$config_map map_from=" (map: in $config)"
fi
if [ -z "$map" ]; then
    echo "[herover] ERROR: no map. Set map: name: in $config, or give one: bash start.sh <map>" >&2
    exit 2
fi
wall_height=${wall_height:-${config_wall_height:-0.1}}

# The workspace's setup.bash, which every pane sources first (pre_window in
# session.yml): a tmux server that is already running gives new panes its own
# environment, not this shell's.
if ! herover=$(ros2 pkg prefix herover 2> /dev/null); then
    echo "[herover] ERROR: herover not found. Build it and source install/setup.bash" >&2
    exit 1
fi
setup=$(dirname "$herover")/setup.bash        # install/herover (colcon's default)
[ -f "$setup" ] || setup=$herover/setup.bash  # install (--merge-install)
if [ ! -f "$setup" ]; then
    echo "[herover] ERROR: no setup.bash in or next to $herover, where herover is installed" >&2
    exit 1
fi

if ! hero_sim=$(ros2 pkg prefix --share hero_sim 2> /dev/null); then
    echo "[herover] ERROR: hero_sim not found. Build it in this workspace and source install/setup.bash" >&2
    exit 1
fi
case "$map" in
    */*) map_file=$map ;;
    *) map_file=$hero_sim/maps/$map/$map.yaml ;;
esac
if [ ! -f "$map_file" ]; then
    echo "[herover] ERROR: image map not found: $map_file$map_from. hero_sim has:" >&2
    for file in "$hero_sim"/maps/*/*.yaml; do echo "  $(basename "$file" .yaml)" >&2; done
    exit 1
fi

# tmuxinator would only attach to it, and the new map and arguments be ignored.
if tmux has-session -t =herover 2> /dev/null; then
    echo "[herover] ERROR: already running." >&2
    echo "  See it:  tmux attach -t herover" >&2
    echo "  Stop it: tmux kill-session -t herover" >&2
    exit 1
fi

# What octomap.launch.py reads: a hero_sim scenario with a map and no robots.
scenario=${TMPDIR:-/tmp}/herover/herover_stack.yaml
mkdir -p "$(dirname "$scenario")"
printf 'sim:\n  map: "%s"\n  wall_height: %s\n' "$(realpath "$map_file")" "$wall_height" > "$scenario"

# session.yml reads these. Not tmuxinator's key=value settings as in hero_sim:
# those are cut at the second =, so name:=value does not survive.
export HEROVER_SETUP=$setup
export HEROVER_SCENARIO=$scenario
export HEROVER_STACK_ARGS="${stack_args[*]@Q}"
export HEROVER_RVIZ=$hero_sim/config/sim.rviz

cd "$(dirname "$(readlink -f "$0")")"
tmuxinator start -p session.yml
