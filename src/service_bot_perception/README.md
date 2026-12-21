# service_bot_perception: follow a person with the phone camera

The robot uses your phone as its camera, finds people in the picture, locks
on to the closest one and follows them, keeping about 1 m away.

- **Camera** (phone): tells the robot *where* the person is (left / right).
- **Lidar** (RPLIDAR): tells it *how far* away they are.
- **Nav2**: plans a path to the person around obstacles and drives.
- **Detector**: YOLO (recommended) or OpenCV HOG (no install, weaker).

```
phone (IP Webcam app) --Wi-Fi--> phone_camera --/camera/image_raw--> person_follower
                                              /scan (lidar) + TF ------^      |
                                                    person's spot on the map  v
                                               Nav2 (navigate_to_pose + /goal_update) --/cmd_vel--> robot
```

## 1. Phone setup (once)

1. **Android:** install **IP Webcam** (by Pavel Khlebovich) from the Play
   Store. In its settings set *Video resolution* to `640x480` and
   *Quality* to about `50`. Tap **Start server**. The screen shows an
   address like `http://192.168.1.23:8080`. Your camera URL is that address
   plus `/video`, e.g. `http://192.168.1.23:8080/video`.

   **iPhone:** use any app that gives an MJPEG stream URL (e.g. DroidCam,
   whose stream is usually `http://<ip>:4747/video`). Check the URL in a
   browser first.
2. Put the laptop and phone on the **same network**. College Wi-Fi often
   blocks devices from talking to each other, so the easiest way is: turn
   on the phone's **hotspot** and connect the robot laptop to it.
3. Test: open the URL in the laptop's browser. You should see live video.
4. Mount the phone on the **front of the robot, in landscape, facing
   forward**, in the middle (left/right) and about 30 to 60 cm above the
   floor, tilted slightly up so a standing person's whole body is visible
   at 1 to 2 m. Turn off screen lock / battery saver for the app.

## 2. Install (once)

```bash
cd ~/service_bot                       # your workspace
# copy this folder to ~/service_bot/src/service_bot_perception, then:
sudo apt install python3-opencv python3-numpy ros-$ROS_DISTRO-rqt-image-view
# YOLO person detector (downloads a 6 MB model the first time it runs):
pip3 install ultralytics lap "numpy<2"                       # Ubuntu 22.04 / Humble
# pip3 install ultralytics lap --break-system-packages      # Ubuntu 24.04 / Jazzy
colcon build --packages-select service_bot_perception --symlink-install
source install/setup.bash
```

With `--symlink-install` you can edit `config/person_follow.yaml` without
rebuilding. The first YOLO run needs internet to download `yolov8n.pt`.

## 3. Run

There are two modes:

- **`mode:=nav2` (default, recommended).** The follower works out where the
  person is **on the map** and gives that spot to Nav2 as a goal that moves
  with them. Nav2 plans a path around obstacles (chairs, tables, walls) and
  drives, just like a 2D Goal Pose. If the person **disappears** (e.g. turns a
  corner), the robot drives to where they were heading, turns that way to look
  for them, and picks up again the person closest to that spot (not just
  anyone). Needs Nav2 running and localized.
- **`mode:=direct`.** No Nav2: the robot turns and drives straight at the
  person. It can't steer around obstacles, it only stops in front of them.
  Use it only where there is open space, or where you have no map.

**Put the robot on the floor with space around it, and keep a hand near the
power switch the first time.**

### nav2 mode

1. Terminal 1, robot hardware + Nav2 **exactly as you do for go_to**
   (robot_hw + Nav2 on `real_map2`), and open RViz.
2. Set **2D Pose Estimate** in RViz and check the scan lines up with the walls.
3. Terminal 2, camera + follower:

   ```bash
   ros2 launch service_bot_perception person_follow.launch.xml phone_url:=http://192.168.1.23:8080/video
   ```

4. Stand 1.5 to 2 m in front of the robot and walk. The terminal says
   `following with Nav2, person 1.6 m away`. In RViz you see Nav2's path to
   you; add a *Pose* display for `/person_follower/person_pose` to see where
   it thinks you are.

When you go out of view it logs `Person lost, going to where they should be
(x, y)`, then `looking around for the person`, and after a full turn
`Person not found. Waiting for them to come back.` Step in front of the
camera again and it carries on.

Do not run `go_to` or teleop at the same time. Everything else in your Nav2
setup (velocity smoother, collision monitor, ...) stays as it is.

### direct mode

Do **not** run Nav2 (both would drive `cmd_vel`). Terminal 1:
`ros2 launch service_bot_bringup robot_hw.launch.xml`, terminal 2:

```bash
ros2 launch service_bot_perception person_follow.launch.xml mode:=direct phone_url:=http://192.168.1.23:8080/video
```

### Camera window

The person being followed has a **green** box, other people **orange**. The
terminal prints what it is doing every 2 s, including `detector X fps`.

### Pause / resume

```bash
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: false}"   # stop
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: true}"    # follow
```

Or start paused with `enabled:=false`. Pausing also cancels the Nav2 goal.

### Launch options

| Option | Default | Meaning |
|---|---|---|
| `phone_url` | `http://192.168.1.23:8080/video` | camera URL; `0` = USB webcam |
| `mode` | `nav2` | `nav2` = Nav2 drives around obstacles, `direct` = no Nav2 |
| `detector` | `yolo` | `hog` needs no pip install, but is slow and misses people |
| `follow_distance` | `1.0` | metres to keep (write it with a decimal point, e.g. `1.5`) |
| `enabled` | `true` | start following straight away |
| `view` | `true` | open the camera window |

Everything else is in `config/person_follow.yaml`.

## 4. Tuning and troubleshooting

| Problem | Fix |
|---|---|
| `no TF map -> base_footprint` | Nav2 isn't localized: set 2D Pose Estimate (or run SLAM). |
| `Nav2 is not running` / `Nav2 rejected the goal` at start | Start Nav2 first and wait for it to be active; the follower retries every second. |
| `Nav2 stopped following ... Retrying` | No path to the person (e.g. they stand in a doorway the robot doesn't fit through). |
| Follows someone else after losing you | Lower `reacquire_radius` / `reacquire_growth`. |
| Gives up too soon when you turn a corner | Raise `predict_time` / `predict_max_dist` (1 s / 1 m). |
| `Cannot open http://...` | App not running, wrong IP, or not on the same network. Open the URL in the laptop browser first. |
| Camera window shows only a **gray gradient** | That is rqt's "no image received yet" picture: the follower is not publishing. Look at the `person_follower` lines in the launch terminal. Usually YOLO is still downloading its model, or a Python package is missing (`ultralytics`, `lap`); the error says which. |
| `people in view` stays 0 | Stand back so most of your body is in the picture, good light, phone in landscape. Try `confidence: 0.3`. |
| Picture sideways / upside down | `rotate: 90`, `180` or `270` in the yaml (phone_camera section). |
| Video lags a lot | Lower the resolution in the IP Webcam app, keep `width: 640`, use the phone hotspot. |
| Turns the **wrong way** (away from you) | The camera image is mirrored: in IP Webcam turn off *mirror / flip*. Using the front camera mirrors too, use the back camera. |
| Turns right but overshoots / wobbles | Lower `k_angular` (e.g. `1.0`) or `max_angular`. |
| Too slow to react | Raise `k_angular` / `k_linear` a little. Use `yolo_imgsz: 320` for more frames per second. |
| Says `distance ... (camera)` all the time, never `(lidar)` | The lidar misses your legs. The follower reads the lidar's mounting angle from TF (look for `Lidar yaw from TF: 90.0 deg` at start). If TF is missing it uses `scan_yaw_offset`, which must equal `lidar_yaw` in robot_hw (1.5708). |
| `BLOCKED, obstacle at ...` | Something is within `stop_distance` (0.4 m) in front. This is the safety stop. |
| Detection very slow (< 3 FPS) | Use `yolo_imgsz: 320`. With an NVIDIA GPU set `device: "0"`. |

Check the topics:

```bash
ros2 topic hz /camera/image_raw     # about 15 Hz
ros2 topic echo /cmd_vel            # commands while following
```

## Files

- `service_bot_perception/phone_camera.py`: reads the phone stream, publishes `/camera/image_raw`
- `service_bot_perception/person_follower.py`: the follower node
- `service_bot_perception/follow_logic.py`: the maths (angle, distance, tracking, prediction), unit tested
- `behavior_trees/follow_person.xml`: Nav2 behavior tree that follows the moving goal
- `service_bot_perception/detectors.py`: YOLO and HOG detectors
- `config/person_follow.yaml`: all settings
- `launch/person_follow.launch.xml`
