# service_bot_perception: follow a person with the phone camera

The robot uses your phone as its camera, finds people in the picture, locks
on to the closest one and follows them, keeping about 1 m away.

- **Camera** (phone): tells the robot *where* the person is (left / right).
- **Lidar** (RPLIDAR): tells it *how far* away they are, and stops it before
  it hits anything.
- **Detector**: YOLO (recommended) or OpenCV HOG (no install, weaker).

```
phone (IP Webcam app) --Wi-Fi--> phone_camera --/camera/image_raw--> person_follower --/cmd_vel--> odom_bridge --> ESP32
                                                      /scan (lidar) ------^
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

**Put the robot on the floor with space around it, and keep a hand near the
power switch the first time.**

Terminal 1, robot hardware (motors + lidar), as you already do:

```bash
ros2 launch service_bot_bringup robot_hw.launch.xml
```

Terminal 2, camera + follower (put your phone's URL here):

```bash
ros2 launch service_bot_perception person_follow.launch.xml phone_url:=http://192.168.1.23:8080/video
```

A window opens with the camera view: the person being followed has a
**green** box, other people **orange**. The terminal prints what it is doing
every 2 s, for example `following: angle +5 deg, distance 1.42 m (lidar)`.

Stand 1.5 to 2 m in front of the robot, then walk slowly. It turns to face
you and keeps about 1 m away. If you step out of view it stops; after 2 s
it locks on to whoever is the closest person it sees next.

**Do not run Nav2 at the same time**: both would send `cmd_vel` and fight.
SLAM (slam_toolbox) together with following is fine and even builds a map
while you walk the robot around.

### Pause / resume

```bash
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: false}"   # stop
ros2 service call /person_follower/enable std_srvs/srv/SetBool "{data: true}"    # follow
```

Or start paused with `enabled:=false`. While paused (or when nobody is seen)
the follower publishes nothing, so keyboard / phone teleop still work.

### Launch options

| Option | Default | Meaning |
|---|---|---|
| `phone_url` | `http://192.168.1.23:8080/video` | camera URL; `0` = USB webcam |
| `detector` | `yolo` | `hog` needs no pip install, but is slow and misses people |
| `follow_distance` | `1.0` | metres to keep (write it with a decimal point, e.g. `1.5`) |
| `enabled` | `true` | start following straight away |
| `view` | `true` | open the camera window |

Everything else is in `config/person_follow.yaml`.

## 4. Tuning and troubleshooting

| Problem | Fix |
|---|---|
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
- `service_bot_perception/follow_logic.py`: the maths (angle, distance, tracking), unit tested
- `service_bot_perception/detectors.py`: YOLO and HOG detectors
- `config/person_follow.yaml`: all settings
- `launch/person_follow.launch.xml`
