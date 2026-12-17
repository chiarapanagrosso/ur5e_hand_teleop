# UR5e hand teleoperation — Docker setup

A UR5e in Gazebo, to be teleoperated by tracking your hand with the laptop webcam.
Everything runs in **one Docker container** with ROS 2 Humble, Gazebo Fortress, the
Universal Robots packages, MoveIt 2 and MediaPipe.

Current stage, **milestone 1**: the simulated UR5e moves in Gazebo, and your palm pose
from the webcam shows up in RViz. The two are not connected yet.

## Docker in five lines

- **Image**: a frozen filesystem with everything installed, built once from `docker/Dockerfile`.
- **Container**: a running copy of the image, isolated from the laptop except for what
  `compose.yaml` shares with it: the webcam, the screen, the GPU and the `src/` folder.
- **`docker compose ...`**: commands that read `compose.yaml` (and `.env`), so you never
  type long `docker run` lines. Run them from this folder.
- Files in `src/` live on the laptop. Edit them with your usual editor and build inside the container.
- Anything else you change inside the container is lost when it is recreated. To keep a change, put it in the `Dockerfile`.

## Folder layout

```
compose.yaml          how the container is started (devices, GPU, folders)
.env                  settings read by compose: user id, ROS_DOMAIN_ID, webcam device
docker/Dockerfile     how the image is built
docker/entrypoint.sh  sources ROS when the container starts
docker/ros_env.sh     sourced by every shell in the container
scripts/allow_x.sh    lets the container open windows on your screen
src/hand_tracker/     ROS package: webcam -> palm pose, pinch, confidence
```

## One-time setup

1. **Disk space.** The image needs about 8 GB, plus temporary space while downloading.
   Docker stores images on the root partition. Check with `df -h /` and make sure at
   least 12 GB are free.
2. **GPU check.** This must print your NVIDIA GPU:
   ```bash
   docker run --rm --gpus all ubuntu:22.04 nvidia-smi
   ```
3. **Build the image** (20–40 minutes the first time):
   ```bash
   docker compose build
   ```
   The build ends with a check that MediaPipe and ROS import together. You should see
   `mediapipe 0.10.21 ... numpy 1.26.x` and `ROS Python imports OK`.

## Every session

```bash
./scripts/allow_x.sh        # once per login: allow windows from the container
docker compose up -d        # start the container in the background
docker compose exec ros bash   # open a shell inside it (repeat in more terminals)
```

Inside the container, build the workspace (needed after changing code in `src/`):

```bash
cd /ws && colcon build --symlink-install && source install/setup.bash
```

When you are done, on the laptop:

```bash
docker compose down         # stop and remove the container; src/ and build results stay
```

## Milestone 1 tests

### A. The screen and GPU work

In a container shell:

```bash
glxinfo -B | grep "OpenGL renderer"
```

Expected: a line naming your NVIDIA GPU. If it says `llvmpipe` or `Mesa Intel`,
Gazebo will render on the CPU or the Intel GPU and be slow.

### B. The UR5e moves in Gazebo

Terminal 1:

```bash
ros2 launch ur_simulation_gz ur_sim_control.launch.py ur_type:=ur5e
```

Expected: Gazebo and RViz open with the UR5e standing upright. The log shows
`joint_state_broadcaster` and `joint_trajectory_controller` loaded and activated.

Terminal 2:

```bash
ros2 launch ur_robot_driver test_joint_trajectory_controller.launch.py
```

Expected: the arm moves back and forth between a few poses, both in Gazebo and in RViz.

### C. The webcam is visible in the container

```bash
v4l2-ctl --list-formats -d /dev/video0
```

Expected: a list containing `MJPG` and/or `YUYV`. If the device is not found, try
`CAMERA_DEVICE=/dev/video1` in `.env`, then `docker compose up -d` again.

### D. Hand tracking

```bash
ros2 launch hand_tracker hand_tracker.launch.py
```

Expected:

- A window `hand_tracker` with the mirrored webcam image. With your hand in view,
  the landmarks are drawn and the green text shows the hand side, distance `z`, pinch
  and score. The rate shown should be about 25–30 Hz.
- RViz with the camera image and a `hand_palm` frame that follows your hand in front
  of `hand_camera_link`.

In a second shell:

```bash
ros2 topic hz /hand/pose          # about 25-30 Hz while your hand is visible
ros2 topic echo /hand/pose        # position in metres, camera frame (x right, y down, z forward)
ros2 topic echo /hand/pinch       # thumb-index distance in metres
```

Checks:

| Action | Expected change |
|---|---|
| Move the hand towards the camera | `position.z` decreases |
| Move the hand up | `position.y` decreases (y points down) |
| Touch thumb and index tips | `/hand/pinch` drops below about 0.02 |
| Hide the hand | `/hand/pose` stops; `/hand/confidence` reads 0.0 |

The distance scale depends on `horizontal_fov_deg` in
`src/hand_tracker/config/hand_tracker.yaml`, an estimate of the webcam's field of view.
With your hand 50 cm from the camera, `z` should read roughly 0.5. If it is consistently
off, adjust that value: a larger angle gives smaller distances.

## Palm frame

Origin at the centre of the palm. **x** points from the wrist towards the middle finger,
**y** towards the thumb side, and **z** out of the back of the hand (right hand) or out of
the palm (left hand). The pose is unfiltered; smoothing will happen in the teleoperation node.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `cannot open display` / `Authorization required` | Run `./scripts/allow_x.sh` on the laptop, then retry. |
| `could not select device driver "nvidia"` | NVIDIA Container Toolkit not configured: `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker`. |
| `Cannot open camera /dev/video0` | Another program is using the webcam (browser, video call), or the device number is wrong; see test C. |
| Topics from the container not visible on the laptop | Expected: the container uses `ROS_DOMAIN_ID=42`. Export the same value on the laptop to see them. |
| `no space left on device` during build | Free disk space, then run `docker builder prune` and build again. |
