# herover

## Quick start

1. Get the latest code and build it:

   ```bash
   cd ~/ros2_ws/src/herover
   git pull
   cd ~/ros2_ws
   colcon build --packages-select herover --symlink-install
   source install/setup.bash
   ```

   `git pull` refuses because of `config/robots.yaml`? Run
   `git checkout config/robots.yaml` and pull again (step 3 finds the IPs again).

2. Connect to the same WiFi as the herovers.
3. Get the robots' IPs:

   ```bash
   cd ~/ros2_ws/src/herover
   scripts/update_robot_ips.sh
   ```

   Every robot must show `answers ping`. Robot not found? Find
   `herover-<id>` in your router's client list, put its IP as `host:` in
   `config/robots.yaml`, and check that `ping <ip>` answers.
4. Start (robots on blocks or with room to move):

   ```bash
   bash startup/start.sh
   ```

5. Drive with the keyboard, in another terminal:

   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard \
     --ros-args -r __ns:=/herover_1 -p speed:=0.10 -p turn:=0.5
   ```

   Or play gamepad roulette: one Logitech F710 that jumps between the robots by
   itself. Instead of steps 4 and 5:

   ```bash
   bash startup/start_christmass.sh
   ```

   Right stick moves, left stick turns, LB or RB is turbo, A swaps the robot.
   There is no enable button, and at every swap **all** robots go crazy by
   themselves for a few seconds. Then find out which one is yours (X gives it
   away). Robots, order, timing, speeds, craziness: `config/christmass.yaml`.
   Sound meanwhile, on the laptop: `python3 scripts/christmass_music.py`
   ([details](docs/reference.md#gamepad-roulette)).

## Checks, with OptiTrack running

1. You get `/poses`:

   ```bash
   ros2 topic echo --once /poses
   ```

2. You get `herover_1`'s pose:

   ```bash
   ros2 topic echo --once /herover_1/pose
   ```

## Good to know

- **Your code:** publish a `Twist` on `/herover_N/cmd_vel` (m/s, rad/s; x
  forward, y left, z counter-clockwise). Keep publishing: about 2 s after the
  last message the robot stops. Read the robot on `/herover_N/odom` or
  `/herover_N/pose`. Top speed is about 0.19 m/s; faster commands are scaled
  down.
- **Motive:** name each rigid body exactly `herover_N` (underscore, not
  hyphen), with its x axis to the robot's front. Otherwise odom is rotated.
- **Robot switched on late, or `config/robots.yaml` changed?** Stop and run
  `start.sh` again.
- **Battery (3S):** charge to 12.0-12.2 V at most, stop at about 10.3 V. Keep the
  beeper on the balance lead of the battery. If it beeps, stop, unplug the battery immediately and tell
  the TA. Unplug it when you are done. Charge on a balance charger, never
  unattended. Do not use a swollen or damaged battery.

## About the herovers

![herover dimensions: wheel diameter A, wheelbase B, track width C](docs/robot_dimensions.svg)

- **Mecanum wheels:** it drives in any direction, strafes sideways and turns
  on the spot. Wheels 79 mm (A), wheelbase 122 mm (B), track 200 mm (C).
- **Motors:** four ROBOTIS DYNAMIXEL XL430-W250 in velocity mode, capped at
  45 rpm: about 0.19 m/s, or 1.2 rad/s (66°/s) turning on the spot.
- **Boards:** an ESP32 for WiFi, and a motor controller that turns your
  `Twist` into wheel speeds: an OpenRB-150 on some robots, an Arduino Uno on
  others. They drive the same.
- **A command's path:**

  ```
  your node → /herover_N/cmd_vel → cmd_vel_bridge (PC) → WiFi (UDP) → ESP32 → serial → motor controller → wheels
  ```

- **One-way:** the robots send nothing back. Pose and velocity come only from
  OptiTrack; the velocity in `/herover_N/odom` is computed from consecutive
  poses.
- **Watchdog:** the robot also stops by itself when it hears nothing for 2 s
  (WiFi lost, PC crashed).
- **LED:** the ESP32's onboard LED flickers while commands for that robot
  arrive. Dark while you publish: the robot is off or has the wrong IP.

### Robots

| Robot | ESP32 hostname | IP (last seen) |
|---|---|---|
| `herover_1` | `herover-1` | 192.168.0.77 |
| `herover_2` | `herover-2` | 192.168.0.79 |
| `herover_3` | `herover-3` | 192.168.0.81 |
| `herover_4` | `herover-4` | 192.168.0.83 |

IPs can change; step 3 finds the current ones.

### Topics and frames

| Topic | Type | What |
|---|---|---|
| `/herover_N/cmd_vel` | `geometry_msgs/Twist` | your command |
| `/herover_N/pose` | `geometry_msgs/PoseStamped` | OptiTrack pose, frame `world` |
| `/herover_N/odom` | `nav_msgs/Odometry` | same pose plus velocity; frame `world`, `child_frame_id` `herover_N`, velocity in the robot's frame |
| `/poses` | `motion_capture_tracking_interfaces/NamedPoseArray` | every rigid body OptiTrack sees |
| `/tf` | `tf2_msgs/TFMessage` | `world` → `herover_N` |
| `/map` | `nav_msgs/OccupancyGrid` | the maze shown in RViz, frame `world` |
