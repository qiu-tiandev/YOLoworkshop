#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh

# ros2 run nav2_map_server map_saver_cli -f $WORKSPACE/map

SOURCE_DIR=$WORKSPACE/map.yaml
DEST_DIR=robot@$ROBOT_IP:/home/robot/tb3_yolo_rbt/src/tb3_yolo_bringup/maps/

# cd $SOURCE_DIR
sshpass -p $1 rsync -a --inplace $WORKSPACE/map.yaml $DEST_DIR
sshpass -p $1 rsync -a --inplace $WORKSPACE/map.pgm $DEST_DIR
echo "Uploaded map. Run ./bd.sh on robot"
