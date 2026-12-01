#!/bin/bash
# Start the herover tmux session (layout in session.yml): the drive stack for
# every robot in config/robots.yaml (cmd_vel bridge, pose_filter, gamepad), and
# the octomap and /map of one of hero_sim's image maps.
#
#   bash start.sh                               # DEFAULT_MAP below
#   bash start.sh hard_maze_4x4                 # an image map from hero_sim's maps/
#   bash start.sh path/to/my_map.yaml           # any map .yaml (relative to where you run this)
#   bash start.sh teleop:=false                 # name:=value goes to herover.launch.py, except
#   bash start.sh random_4x4 wall_height:=0.5   # ... wall_height, the map's walls in m
#
# hero_sim must be built in the same workspace: its maps and its
# octomap.launch.py are used as they are (its simulator is not started).
#
# The bridge sends every cmd_vel to the robots: put them on blocks or give
# them room first. Stop it with: tmux kill-session -t herover
set -e

# Edit to change your day-to-day defaults.
DEFAULT_MAP=simple_maze_4x4
DEFAULT_WALL_HEIGHT=0.1   # m, low enough to see the robots over the walls in RViz

map='' wall_height=$DEFAULT_WALL_HEIGHT stack_args=()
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
map=${map:-$DEFAULT_MAP}

if ! hero_sim=$(ros2 pkg prefix --share hero_sim 2> /dev/null); then
    echo "[herover] ERROR: hero_sim not found. Build it in this workspace and source install/setup.bash" >&2
    exit 1
fi
case "$map" in
    */*) map_file=$map ;;
    *) map_file=$hero_sim/maps/$map/$map.yaml ;;
esac
if [ ! -f "$map_file" ]; then
    echo "[herover] ERROR: image map not found: $map_file. hero_sim has:" >&2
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
export HEROVER_SCENARIO=$scenario
export HEROVER_STACK_ARGS="${stack_args[*]@Q}"

cd "$(dirname "$(readlink -f "$0")")"
tmuxinator start -p session.yml
