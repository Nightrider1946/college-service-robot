# service_bot_navigation: named locations

Save spots on the map by name (office, library, gate, ...) and send the robot
there with Nav2, one place or a whole route.

Locations are stored in `~/service_bot/locations.yaml` (map frame, x/y in
metres, yaw in radians). Use `--file` or `export SERVICE_BOT_LOCATIONS=...`
for another file. Locations only make sense on the map they were saved on, so
keep one file per map. See `config/locations_example.yaml` for the format.

## Build

```bash
cd ~/service_bot            # your workspace
sudo apt install ros-$ROS_DISTRO-nav2-simple-commander python3-yaml
colcon build --packages-select service_bot_navigation
source install/setup.bash
```

## 1. Record locations

1. Start the robot and Nav2 on the real map exactly as you do now
   (robot_hw + Nav2 with `real_map2` / `real_map2_fixed_v2.pgm`) and open RViz.
2. Set **2D Pose Estimate** in RViz and check the laser scan lines up with the
   walls.
3. Drive the robot to the first spot (teleop, phone teleop, or a 2D Goal Pose)
   and face it the way it should face when it arrives.
4. In a new terminal:

   ```bash
   ros2 run service_bot_navigation save_location office --map-name real_map2
   ```

   This reads the robot's current pose from TF (`map -> base_footprint`).
5. Repeat for each place: `save_location library`, `save_location gate`,
   `save_location home`, ...

Other ways to record / manage:

```bash
# Click a spot in RViz instead of driving there ("Publish Point" tool),
# heading given in degrees (0 = map +x, 90 = map +y):
ros2 run service_bot_navigation save_location library --click --yaw 90

# All places marked on real_map2_fixed_v2.pgm in one go (no robot needed):
bash $(ros2 pkg prefix service_bot_navigation)/share/service_bot_navigation/config/save_real_map2_locations.sh ~/service_bot/maps/real_map2.yaml

# Use a pixel of the map image (column, row from the top-left), no robot needed.
# the spots marked on real_map2_fixed_v2.pgm:
ros2 run service_bot_navigation save_location home --pixel 174 544  --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location lift --pixel 433 1199 --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location water_filter_2 --pixel 260 1569 --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location gym --pixel 622 1468 --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location water_filter_1 --pixel 174 511 --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location water_filter_3 --pixel 691 1518 --map-yaml ~/service_bot/maps/real_map2.yaml
ros2 run service_bot_navigation save_location cabin --pixel 553 544 --map-yaml ~/service_bot/maps/real_map2.yaml

ros2 run service_bot_navigation save_location --list      # show all
ros2 run service_bot_navigation save_location --remove gate
ros2 run service_bot_navigation save_location office      # again = overwrite
```

You can also edit the YAML by hand.

## 2. Send the robot

Nav2 must be running and localized (2D Pose Estimate set), then:

```bash
ros2 run service_bot_navigation go_to office                     # one place
ros2 run service_bot_navigation go_to office library gate        # in order
ros2 run service_bot_navigation go_to office library --wait 10   # pause 10 s at each
ros2 run service_bot_navigation go_to library gate --loop        # patrol until Ctrl+C
ros2 run service_bot_navigation go_to office gate --through      # don't stop in between
ros2 run service_bot_navigation go_to --list
```

Useful options:

| Option | What it does |
| --- | --- |
| `--initial-pose home` | Tells AMCL the robot is standing at saved location `home`, so you can skip 2D Pose Estimate when you always start from the same spot. |
| `--wait S` | Pause S seconds at every stop. |
| `--loop` | Repeat the route until Ctrl+C. |
| `--keep-going` | If one place can't be reached, skip it and carry on. |
| `--timeout S` | Give up on one leg after S seconds (default 300). |
| `--localizer slam` | Use while slam_toolbox (not AMCL) is localizing. |

Ctrl+C cancels the current goal so the robot stops.

The script waits for Nav2 to be active and for an AMCL pose before moving. It
deliberately does not use `waitUntilNav2Active()` with AMCL, because that call
keeps publishing a (0, 0) initial pose until AMCL answers, which can throw away
the 2D Pose Estimate you set in RViz.

## 3. Control from a web page (phone / laptop)

`web_control` serves a page with one button per saved location, a big STOP
button, the status (navigating / arrived / failed) and the robot on the map.
It only uses the Python standard library, so there is nothing else to install
and the phone does not need internet.

1. Start the robot and Nav2 on the real map as usual, and localize it
   (2D Pose Estimate, or the "Robot is standing at" box on the page).
2. In a new terminal on the robot computer:

   ```bash
   ros2 run service_bot_navigation web_control
   ```

   It prints the address, e.g. `http://192.168.1.42:8080`.
3. Open that address on a phone or laptop on the **same Wi-Fi**.

Buttons are re-read from `locations.yaml` every second, so locations saved
with `save_location` appear without restarting. A location still at
`0, 0, 0` is shown as "not recorded" and asks before driving there.

| Option | What it does |
| --- | --- |
| `--port 8080` | Web port. |
| `--file PATH` | Locations file (default `~/service_bot/locations.yaml`). |
| `--base-frame base_footprint` | Robot frame used for the position on the map. |
| `--timeout 300` | Cancel a goal that takes longer than this many seconds. |

STOP cancels the Nav2 goal and also sends one zero `cmd_vel`. Anyone on the
same network who opens the page can drive the robot, so only run it on a
network you trust. If the page does not open, check the firewall
(`sudo ufw allow 8080`) and that both devices are on the same network
(some college Wi-Fi blocks device-to-device traffic; a phone hotspot works).
