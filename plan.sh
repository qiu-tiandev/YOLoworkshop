#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source install/setup.bash
source params.sh

# Standalone A* planning demo / real-run planner bring-up.
#   ./plan.sh                              # saved map, RViz, tours every end
#   ./plan.sh explore_drive:=true          # also publish the tour on /path
#   ./plan.sh demo:=false explore:=false   # real run: planner only
#   ./plan.sh map:=$HOME/tb3_yolo/map.yaml
ros2 launch "$WORKSPACE/src/tb3_yolo_pc/launch/plan.launch.py" "$@"
