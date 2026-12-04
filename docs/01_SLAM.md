1&emsp;Setting Up Robot and Simultaneous Localization and Mapping (SLAM)
==============

***2026 TurtleBot3 YOLO Workshop***

**&copy; Lai Yan Kai, National University of Singapore**

*SLAM creates a map out of an unknown static environment for subsequent navigation tasks.*

# Table of Contents

[1&emsp;Background](#1background)

&emsp;[1.1&emsp;Modified Turtlebot3 Burger](#11modified-turtlebot3-burger)

&emsp;[1.2&emsp;SLAM](#12slam)

[2&emsp;Setup Terminals](#2setup-terminals)

[3&emsp;Configure Robot Number in `params.sh`](#3configure-robot-number-in-paramssh)

[4&emsp;Switch On Robot](#4switch-on-robot)

[5&emsp;SSH into Robot](#5ssh-into-robot)

[6&emsp;Bringup the Robot](#6bringup-the-robot)

[7&emsp;Teleoperate the Robot](#7teleoperate-the-robot)

[8&emsp;Map the Playing Field with SLAM](#8map-the-playing-field-with-slam)

&emsp;[8.1&emsp;Reading the RViz Display](#81reading-the-rviz-display)

[9&emsp;Localize the Robot](#9localize-the-robot)

# 1&emsp;Background

<!-- ![](img/rb0200.png) -->
## 1.1&emsp;Modified Turtlebot3 Burger

The Turtlebot3 burger used in this workshop is modifed to have the following hardware:
- Raspberry Pi 5, 8GB.
- Raspberry Pi Camera V3.
- RPLiDAR C1.
- BE200 WiFi 7 chip.

Typically, heavy algorithmic computation occurs on the PC, while the robot transmits sensor information to the PC. These algorithms include SLAM, path planning, localization or object detection tasks.

However, because of the modifications, the computations are shifted to the robot instead of the PC. This is to allow the robot to run autonomously in case the WiFi network becomes congested when too many robots connect to it.

## 1.2&emsp;SLAM

When deploying robots, we typically map out the environment where the robot operates in first, before perform the tasks later with the map. Consider a robot floor cleaner. There is always an initial setup to map out the space for cleaning, before the cleaning itself can occur. 

This mapping is only done once, since the space is static does not usually change. Furniture stays where they are, and the walls do not move. Having this static information allows the robot find its position in the space at all times using localization algorithms. Even if there are dynamic moving  obstacles, as long as a large part of what the robot detects is the static surroundings, the robot would still be able to find a good estimate of where it is.

Localization is usually done by LiDAR sensors.

# 2&emsp;Setup Terminals

We will setup the terminals as shown, in a $2\times2$ layout. From the top-left in clockwise direction, let's call the terminals **RbtA**, **RbtB**, **CmpB**, and **CmpA**.

![](img/2x2.png)

1. On the computer, press `Ctrl+Alt+T` to start a terminal.

2. Press `Ctrl+Shift+O` to open a new terminal to the bottom.

3. Press `Ctrl+Shift+E` to open a new terminal on the bottom right, so there are two terminals at the bottom.

4. Click the terminal above, or press `Ctrl+Tab`, and press `Ctrl+Shift+E` to open a new terminal on the top right.

5. You may reorganize the terminals by dragging the red bars on each terminal.

6. You should notice that all terminals are in the `~/tb3_yolo` directory (look at the bottom left on each terminal).

The two terminals on the top are meant for the robot, while the two terminals at the bottom are meant for the computer.

# 3&emsp;Configure Robot Number in `params.sh` 

Here we will launch the code editor (VSCode) and configure the robot number. The robot number must be configured so that the PC can communicate with the robot.

1. In terminal **CmpA**, launch Visual Studio Code (VSCode) with:

    ```bash
    code .
    ```

2. In VSCode, open `params.sh`, and confirm that the number beside `ROS_DOMAIN_ID` is the same as the number on your robot. If you make any changes, save the changes with `Ctrl+S`.


# 4&emsp;Switch On Robot

![](img/tbot_jack.png)

Follow the steps below to turn on the robot:

1. Plug the DC jack into the robot's OpenCR board, at the lower platform.


2. Switch on the robot by flipping the switch beside the DC jack.

3. A melody should play, and the LED on the Raspberry Pi 5 on the upper platform should turn green.

# 5&emsp;SSH into Robot

We will SSH into the robots on the terminals **RbtA** and **RbtB**. This will allows us to interact with the robot wirelessly via WiFi.

1. Ensure that the robot has already been switched on.

2. In terminal **RbtA**, ping the robot to see if both the PC and robot are on the network:

    ```bash
    ./ping.sh 
    ```

3. Wait until a response arrives from the robot. The ping may initially be *unreachable*. When the robot is back on the network, you will see response times in milliseconds, as shown below:

    ```
    PING 192.168.68.123 (192.168.68.123) 56(84) bytes of data.
    From 192.168.68.52 icmp_seq=1 Destination Host Unreachable
    From 192.168.68.52 icmp_seq=2 Destination Host Unreachable
    ...
    64 bytes from 192.168.68.123: icmp_seq=16 ttl=64 time=2376 ms
    64 bytes from 192.168.68.123: icmp_seq=17 ttl=64 time=1352 ms
    64 bytes from 192.168.68.123: icmp_seq=18 ttl=64 time=328 ms
    ```

4. Stop the pinging with `Ctrl+C`.

5. In the same terminal **RbtA**, run the following command after replacing `<password>` in the code below with the robot password:

    ```bash
    ./ssh.sh <password>
    ```

6. Repeat the previous step for terminal **RbtB**, so that both **RbtA** and **RbtB** are now logged into the robot.

7. In both terminals **RbtA** and **RbtB**, the terminals should be in the directory `~/tb3_yolo_rbt/`.


# 6&emsp;Bringup the Robot

Bringing up means enabling all the motors and sensors on the robot. This allows us to run algorithms that use the sensor data and move the robot. In order to do so, we must already have logged in to the robot via SSH.

1. Ensure that the terminal **RbtA** is already logged in to the robot from the previous section (i.e. in the `~/tb3_yolo_rbt` folder after running `ssh.sh`).

2. Before running the command in the next step, **place the robot on a flat platform and do not touch the robot**. This is because the command will calibrate the gyro sensor in the inertial measurement unit at the start.

3. Run `./robot.sh`. If successful, you should see:

    - A whole list of screen resolutions `###x###` from the `camera_ros` node.

    - `Start` from the `rplidar_ros` node.

    - After a few seconds, two `Run!` messages from the `turtlebot_node`.

3. We can see if communication to the PC is working by running the following command in terminal **CmpA**.

    ```bash
    ./view_cam.sh
    ```

    Wait for about 10 seconds for the camera feed to show up. 
    
4. `Ctrl+C` terminal **CmpA** when done. Do not `Ctrl+C` the `robot.sh` from terminal **RbtA**.

If the feed does not show up after several seconds, check the [Troubleshooting Guide](04_Troubleshooting.md).
        

# 7&emsp;Teleoperate the Robot

Teleoperate means to use move the robot remotely. We will use `WASDX` keys to move the robot.

1. Ensure that `robot.sh` is running in terminal **RbtA**, which is logged into the robot.

2. In terminal **CmpA**, run the teleoperation with:

    ```bash
    ./teleop.sh
    ```

3. Ensure that terminal **CmpA** is focused while running the teleoperation. Otherwise, and keys you press will not have any effect.

    - Press `W` to increment the forward linear velocity by 0.1 m/s.

    - Press `X` to decrement the forward linear velocity by 0.1 m/s.

    - Press `D` to increment the angular velocity by 0.1 rad/s. (i.e. turn faster to the right).

    - Press `A` to decrement the angular velocity by 0.1 rand/s. (i.e. turn faster to the left).

    - Press `S` to stop.

If the robot does not move, check the [Troubleshooting Guide](04_Troubleshooting.md).

# 8&emsp;Map the Playing Field with SLAM 

![](img/slam.png)

We will now begin mapping the playing field with SLAM. This is to create a map that the robot will use subsequently for the main task.

1. `Ctrl+C` all running scripts in all four terminals.

2. Plug in the battery into the robot.

    ![](img/tbot_batt.png)

3. Ensure that the battery is already pluggined in, and remove the DC jack from the robot.

4. Place the robot at the starting point of the playing field (center of the cell on the bottom-left), pointing in the playing field's +x direction (right).

5. Bringup the sensors in terminal **RbtA**:

    ```bash
    ./robot.sh
    ```

6. Run the SLAM algorithm from the PC in terminal **CmpB**.

    ```bash
    ./slam.sh
    ```

7. Run the teleoperation in terminal **CmpA**.

    ```bash
    ./teleop.sh
    ```

8. Begin to teleoperate and create a map of the playing field. The map does not need to be perfect, most of the corners just needs to be visible.

9. Once the map is formed, go to terminal **CmpA** and stop the teleoperation with `Ctrl+C`. **Do not stop the SLAM in terminal CmpB** 


10. After interrupting, on terminal **CmpA**, save the map and send the map to the robot.

    ```bash
    ./save_map_send_to_rbt.sh <password>
    ```

11. In terminal **RbtB**, re-build the packages on the robot to install the newly transferred map:

    ```bash
    ./bd.sh
    ```

12. You may now stop the SLAM algorithm in terminal **CmpB** with `Ctrl+C`. Only the `robot.sh` should be running in terminal **RbtA**.

## 8.1&emsp;Reading the RViz Display

`./slam.sh` loads the SLAM view from `src/tb3_yolo_pc/rviz/slam.rviz`. It is configured for this robot's RPLiDAR C1 and Cartographer, so the useful displays are already enabled:

- **LaserScan** (cyan points) is the raw `/scan`. It uses *Best Effort* QoS, which is what the LiDAR driver publishes. If the points are missing, check that `robot.sh` is still running in terminal **RbtA**.
- **Map** (grey, white and black cells) is Cartographer's `/map`. It uses *Transient Local* QoS, so the latest map still appears if RViz is restarted while SLAM is running.
- **Cartographer → scan_matched_points2** (green) are the LiDAR points after Cartographer has aligned them. They should sit on the walls of the map. A growing offset between the green points and the map means the robot is losing track of its position; slow down and make sure corners stay visible.
- **Cartographer → Trajectories** is the estimated path travelled by the robot. If the path keeps folding back over itself, scan matching is struggling.
- **TF** shows only the main frames (`map`, `odom`, `base_footprint`, `base_link` and `base_scan`) to keep the view readable. The **Navigation** group is disabled during SLAM because no planner or costmap is running yet.

If the view is empty, first confirm that **Fixed Frame** is `map` and that `robot.sh` is running. If the map appears but the scan does not, the LiDAR is usually not publishing or the scan QoS does not match.

To view a saved map later without bringing up the robot, run:

```bash
./view_map.sh
```

This starts `nav2_map_server` with `map.yaml` and opens RViz with only the **Grid** and **Map** displays. To view a different map, pass its YAML file:

```bash
./view_map.sh /path/to/another_map.yaml
```

# 9&emsp;Localize the Robot

![](img/localize.png)

Localization algorithms, in this case adaptive Monte-Carlo localization (AMCL), helps the robot to find its position based on sensor readings and the map previously generated by SLAM. For this robot, the LiDAR readings are used to generate a representation of the surroundings. AMCL compares this representation to the map, and finds the most likely position. The guess is further refined as the robot moves around, because more information about the surroundings are gathered. 

Each guess of the position is called a particle. The tiny green arrows that you will see later represents one particle, and AMCL uses a weighted average of all particles to get a good guess about the robot's position. If the map contains unique features (e.g. rooms), every particle is able to converge quickly to the true position. However, if the map contains similar looking features at different positions, the particles may converge to these positions, and it may become difficult for convergence to happen. In this workshop, the playing field is designed to have unique features, so localization can occur quickly.

1. To begin localization, make sure that the map is already generated by SLAM from the previous section. 

2. Ensure that the `robot.sh` is running terminal in **RbtA**.

3. In terminal **RbtB**, start the localization using your map.

    ```bash
    ./localize.sh
    ```

4. In terminal **CmpA**, view the localization with

    ```bash
    ./view_run.sh
    ```

5. Once RViz appears, you may be able to see the LiDAR readings (point cloud) along with your SLAM map. Give AMCL an initial pose (position and orientation) estimate by clicking the `2D Pose Estimate` button on the top bar. **Do not confuse** this with `Nav2 Goal` as both buttons have the same icon.

6. Look at where the robot is positioned and which direction it is pointing. You will need to drag and hold the mouse where the robot is. *Click* at your best guess of the robot's position, and then *drag* in the direction of where the robot is pointing. A big green arrow should appear where you click, and point in the direction where you drag it. Do not worry about making the initial guess bad, as you can redo the pose estimate, or rely on the localization later when the robot starts moving.

7. In terminal **CmpB**, begin teleoperation:

    ```bash
    ./teleop.sh
    ```

    Move the robot around the playing field, and observe that the localization will converge to the true position of the robot. Observe the green particles converging as the robot moves. Each green particle is a guess of the robot's position, and since the playing field has unique "rooms", AMCL can quickly identify these features from the LiDAR, causing the particles to converge towards the true position.

    You may move the robot aggressively to appreciate how powerful localization is.

8. Once you are done, you may send `Ctrl+C` on all four terminals.

9. Put the robot back on your table, and connect the DC jack to the OpenCR board of the robot. The DC jack prevents the battery from discharging, and is good practice to connect the DC jack every time the robot is not running on the playing field.