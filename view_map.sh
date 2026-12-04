#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source install/setup.bash
source params.sh

# $1: path to the map YAML file. Defaults to $WORKSPACE/map.yaml.
MAP_YAML=${1:-$WORKSPACE/map.yaml}

ros2 launch "$WORKSPACE/src/tb3_yolo_pc/launch/view_map.launch.py" map:="$MAP_YAML"
