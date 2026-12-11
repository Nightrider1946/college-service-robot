# SLAM on the real bot (stage 1, no ros2_control yet)

What runs:

| Node | Does |
|---|---|
| `odom_bridge` (service_bot_hardware) | `cmd_vel` → `M l r` to ESP32; `E cL cR ...` → `/odom`, TF `odom → base_footprint`, wheel `/joint_states` |
| `robot_state_publisher` | Your URDF: `base_footprint → base_link → lidar_link` etc. |
| `rplidar_node` | A2M12 on `/dev/ttyUSB0` @ 256000, `frame_id: lidar_link`, publishes `/scan` |
| `slam_toolbox` (online async) | `config/slam_real.yaml` (same as sim, `use_sim_time: false`) |

The ESP32 sketch is unchanged. Don't run `motor_test.py` at the same time (it would hold `/dev/ttyACM0`).

## 1. Build (once)

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server ros-jazzy-xacro \
  ros-jazzy-teleop-twist-keyboard python3-serial

# get the code (merge the PR first, or check out its branch)
cd ~ && git clone https://github.com/nightrider1946/college-service-robot.git
cd college-service-robot && git pull

# put the packages in your workspace next to rplidar_ros
# (delete older copies of service_bot_* in ~/ros2_ws/src first if you have them)
ln -s ~/college-service-robot/src/service_bot_* ~/ros2_ws/src/

cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## 2. Pre-flight checks (5 min, do these before mapping)

Close the Arduino Serial Monitor. Wheels off the ground for 2a.

```bash
# terminal 1
ros2 launch service_bot_bringup robot_hw.launch.xml
# terminal 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# terminal 3
ros2 topic echo /odom --field pose.pose.position
```

a. **Encoder signs.** Press `i` (forward). Both wheels go forward and `/odom` x increases. If x decreases or the log shows the robot turning while going straight, flip the wheel that counts backwards:
   `invert_left_encoder:=true` and/or `invert_right_encoder:=true` (or fix `INV_ENC` in the sketch).
   Press `j` (turn left): the logged `yaw` must increase.

b. **Lidar direction.** `rviz2`, fixed frame `base_footprint`, add LaserScan `/scan`. Put a box ~0.5 m in front of the bot. It must appear on the +x (red axis) side. If it shows behind, add `lidar_yaw:=3.14159`. If it's mirrored left/right, set `inverted` to `true` in `robot_hw.launch.xml`.

c. **TF tree.** `ros2 run tf2_tools view_frames` → should show `odom → base_footprint → base_link → lidar_link`.

## 3. Calibrate wheel radius and track width

Measure first with a ruler: wheel diameter / 2 = `wheel_radius`; centre-of-left-tyre to centre-of-right-tyre = `wheel_separation`. Then fine-tune. `odom_bridge` logs `total dist` and `total turn` every 2 s (restart the launch to zero them).

**Straight 1 m:** tape a 1 m line, drive slowly straight along it, stop exactly at the end.
`wheel_radius_new = wheel_radius × 1.0 / total_dist`

**Spin 360°:** mark the floor, spin in place (`j`) exactly one full turn.
`wheel_separation_new = wheel_separation × total_turn_deg / 360`
(do 3 turns and divide by 1080 for better accuracy)

Pass the values as launch args (or change the defaults in the two launch files once you trust them).

## 4. Map

```bash
# terminal 1
ros2 launch service_bot_bringup slam_real.launch.xml wheel_radius:=0.0XX wheel_separation:=0.XX
# terminal 2
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Tips: drive slowly (press `x` in teleop a few times to lower speed), turn slowly, revisit the start point to close the loop. The `map` frame appears after the first scan is processed.

## 5. Save the map

```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/real_map
# also save a slam_toolbox pose graph (lets you continue mapping later)
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/maps/real_map'}"
```

Copy `real_map.pgm/.yaml` into `maps/` in the repo for Nav2 later.

## Troubleshooting

- `Permission denied /dev/ttyACM0 or ttyUSB0`: `sudo usermod -aG dialout $USER` then log out/in (or `sudo chmod 666` the port for now).
- Ports swapped? `ls -l /dev/serial/by-id/` and pass `esp_port:=... lidar_port:=...`.
- Map smears when turning → odometry yaw is wrong: re-check signs (2a) and `wheel_separation` (3).
- `Message Filter dropping message ... queue is full` occasionally is normal; constantly means TF isn't being published (check `odom_bridge` is getting `E` lines).
- "Encoder jump detected": the ESP32 rebooted (brown-out from the motor battery?). Odom continues from where it was.
