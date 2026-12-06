#!/bin/bash
# TurtleBot3 Mission Control launcher.
#
#   ./gui.sh                     # real robot on the current ROS_DOMAIN_ID
#   ./gui.sh --offline           # preview routes without ROS
#   ./gui.sh --map ~/tb3_yolo/map.yaml
#   ./gui.sh --cmd-vel-type twist
#
# Run this on the PC (CmpA/CmpB), after sourcing the workspace and params.sh.
# Do not run run.sh (behavior + controller) or teleop.sh at the same time:
# they also publish /cmd_vel, and two controllers will fight.

WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd "$WORKSPACE" || exit 1

if [ -f install/setup.bash ]; then
    # shellcheck disable=SC1091
    source install/setup.bash
fi
if [ -f params.sh ]; then
    # shellcheck disable=SC1091
    source params.sh
fi
if ! python3 -c "import rclpy" >/dev/null 2>&1; then
    for setup in /opt/ros/*/setup.bash; do
        # shellcheck disable=SC1090
        [ -f "$setup" ] && source "$setup"
        break
    done
fi
export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}

MAP_YAML=${TB3_GUI_MAP:-$WORKSPACE/map_walls.yaml}

if ! python3 -c "import tkinter" >/dev/null 2>&1; then
    echo "Tkinter is missing. Install it with:" >&2
    echo "  sudo apt install python3-tk" >&2
    exit 1
fi

exec python3 "$WORKSPACE/src/tb3_yolo_pc/scripts/nav_gui.py" \
    --map "$MAP_YAML" "$@"
