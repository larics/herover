#!/bin/bash
# Start the gamepad roulette and all it needs, in a tmux session (layout in
# christmass_session.yml): joy_node + joy_roulette in the top pane; below it the
# robot IP lookup and the cmd_vel bridge. Settings: config/christmass.yaml.
#
#   bash start_christmass.sh
#   bash start_christmass.sh joy_dev:=1     # another gamepad
#   bash start_christmass.sh mocap:=true    # any other name:=value goes to herover.launch.py
#
# Sound while the robots go crazy: scripts/christmass_music.py, on the laptop.
#
# No OptiTrack, map or RViz, so hero_sim is not needed. Run this with the
# workspace sourced.
#
# There is no enable button: moving a stick moves a robot, and with crazy: true
# all robots also move by themselves at every jump. Put the robots on blocks or
# give all of them room first. To stop: Ctrl-C in the top pane stops
# the robot, then: tmux kill-session -t herover
set -e

joy_args=() stack_args=(teleop:=false mocap:=false)
for arg; do
    case "$arg" in
        joy_dev:=*) joy_args+=("$arg") ;;
        teleop:=*)
            echo "[herover] ERROR: $arg: joy_teleop would use the same gamepad" >&2
            exit 2 ;;
        *:=*) stack_args+=("$arg") ;;
        *)
            echo "[herover] ERROR: not a name:=value argument: $arg" >&2
            exit 2 ;;
    esac
done

# The workspace's setup.bash, which every pane sources first (see start.sh).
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

# Also start.sh's session: its bridge and joy_teleop must not run next to these.
if tmux has-session -t =herover 2> /dev/null; then
    echo "[herover] ERROR: already running (start.sh or start_christmass.sh)." >&2
    echo "  See it:  tmux attach -t herover" >&2
    echo "  Stop it: tmux kill-session -t herover" >&2
    exit 1
fi

export HEROVER_SETUP=$setup
export HEROVER_JOY_ARGS="${joy_args[*]@Q}"
export HEROVER_STACK_ARGS="${stack_args[*]@Q}"

cd "$(dirname "$(readlink -f "$0")")"
tmuxinator start -p christmass_session.yml
