# UR5e hand teleoperation in Gazebo

Teleoperate a simulated Universal Robots UR5e with your bare hand, tracked by a laptop webcam.
MediaPipe finds the hand in each camera frame, a teleoperation node turns the hand's motion into
tool velocities, and MoveIt Servo turns those into joint commands for the robot in Gazebo.
A key press engages and releases the robot, so it only follows the hand when you want it to.

Everything runs in one Docker container: ROS 2 Humble, Gazebo Fortress, the Universal Robots
packages, MoveIt 2 and MediaPipe.

```
webcam ─▶ hand_tracker ──/hand/pose──▶ teleop_mapper ──/servo_node/delta_twist_cmds──▶ MoveIt Servo
                                          ▲      │                                        │
                       /teleop/set_engaged│      │/teleop/engaged                joint positions
                                          │      ▼                                        ▼
                                     teleop_keyboard (space bar)          forward_position_controller
                                                                                    │
                                                                            UR5e in Gazebo
```

## Requirements

- Ubuntu with an X11 or Wayland (XWayland) desktop
- Docker with the Compose v2 plugin, and your user in the `docker` group
- An NVIDIA GPU with the NVIDIA Container Toolkit (`nvidia-ctk`) configured for Docker
- A webcam (`/dev/video0` by default)
- About 12 GB of free disk space for building the image

## Docker in five lines

- **Image**: a frozen filesystem with everything installed, built once from `docker/Dockerfile`.
- **Container**: a running copy of the image. It only sees what `compose.yaml` shares with it:
  the webcam, the screen, the GPU and the `src/` folder.
- **`docker compose ...`** commands read `compose.yaml` and `.env`. Run them from the repository folder.
- Files in `src/` live on your computer: edit them with any editor and build inside the container.
- Anything else changed inside the container is lost when it is recreated. Lasting changes go in the `Dockerfile`.

## Repository layout

```
compose.yaml            how the container is started: devices, GPU, folders, environment
.env                    user id, ROS domain and webcam device, read by compose
docker/Dockerfile       how the image is built
docker/entrypoint.sh    sources ROS when the container starts
docker/ros_env.sh       sourced by every shell in the container
scripts/allow_x.sh      lets the container open windows on your screen
src/
  hand_tracker/         webcam → palm pose, pinch distance, confidence
  hand_teleop/          teleop_mapper (hand → tool velocity) and teleop_keyboard (clutch)
  workcell_description/ robot model: UR5e with a non-singular start pose
  workcell_bringup/     launch files, and a scripted test for MoveIt Servo
```

## Setup (once)

```bash
git clone git@github.com:chiarapanagrosso/ur5e_hand_teleop.git
cd ur5e_hand_teleop
```

1. **Check `.env`.** `USER_UID` and `USER_GID` must match the output of `id -u` and `id -g`, so that
   files created in `src/` belong to you. Change `CAMERA_DEVICE` if your webcam is not `/dev/video0`.
2. **Check that Docker can use the GPU.** This must print your NVIDIA GPU:
   ```bash
   docker run --rm --gpus all ubuntu:22.04 nvidia-smi
   ```
3. **Build the image.** This takes 20–40 minutes the first time:
   ```bash
   docker compose build
   ```
   The build ends by checking that MediaPipe and ROS import together, printing the MediaPipe,
   OpenCV and NumPy versions and `ROS Python imports OK`.
4. **Build the workspace** inside the container (see the next section for opening a shell):
   ```bash
   colcon build --symlink-install
   ```
   Build results are kept in Docker volumes, so this only needs repeating after code changes.
   With `--symlink-install`, edits to Python files and YAML files take effect without rebuilding;
   new files or packages still need a build.

## Every session

On your computer, from the repository folder:

```bash
./scripts/allow_x.sh          # once per login: allow windows from the container
docker compose up -d          # start the container in the background
docker compose exec ros bash  # open a shell inside it; repeat for more shells
```

The prompt changes to `ros@<your-computer>:/ws$`. New shells load ROS and the workspace
automatically. When you are done:

```bash
docker compose down           # stop and remove the container; code and build results are kept
```

## Teleoperating the robot

Open four shells in the container and start, in this order:

| Shell | Command | What appears |
|---|---|---|
| 1 | `ros2 launch workcell_bringup servo_sim.launch.py` | Gazebo and RViz with the UR5e, elbow bent, tool pointing down |
| 2 | `ros2 launch workcell_bringup hand_teleop.launch.py` | the hand-tracker camera window; the log shows `Servo started: True` |
| 3 | `ros2 run hand_teleop teleop_keyboard` | `Space: engage / release    q: quit` |
| 4 (optional) | `ros2 run tf2_ros tf2_echo base_link tool0` | the tool pose, once per second |

Then:

1. Put your hand in front of the webcam. The camera window shows green text when it is tracked.
2. Click on shell 3, so it receives the key presses, and press **space**. It prints `ENGAGED`.
3. Move and turn your hand: the tool follows. Press **space** again to release.
4. To quit, press **q** in shell 3 (it releases first), then Ctrl+C in shells 2 and 1.

Control is **relative**: at the moment you engage, the node remembers where your hand and the tool
are, and from then on the tool moves by your hand's motion since that moment. Engaging never
makes the robot jump. To reach further, release, bring your hand back and engage again.

The robot also releases by itself when the hand is lost for a moment, and only re-engages when
you press space again.

The default mapping assumes you **face the robot**: moving your hand towards the camera moves the
tool towards the robot base, to your right moves it to your right, and up moves it up. Turn the 3D
view in Gazebo or RViz to look at the robot from the front so that the screen matches.

### Other things to run

| Command | Use |
|---|---|
| `ros2 launch hand_tracker hand_tracker.launch.py` | hand tracking alone, with its own RViz showing the camera image and the palm frame |
| `ros2 run workcell_bringup servo_twist_test` | with shell 1 running and Servo started, moves the tool 10 cm up and back, then 10 cm along x and back: checks the Servo path without the hand |
| `ros2 service call /servo_node/start_servo std_srvs/srv/Trigger {}` | starts Servo by hand (`teleop_mapper` does this on its own) |
| `ros2 service call /teleop/set_engaged std_srvs/srv/SetBool "{data: true}"` | engages without the keyboard; `false` releases |

## Packages, nodes and interfaces

### hand_tracker

`hand_tracker_node` reads the webcam with OpenCV and runs MediaPipe Hands on every frame. From the
21 hand landmarks it recovers the palm pose in metres, using the camera model and solvePnP
between MediaPipe's pixel and metric landmarks.

| Interface | Type | Content |
|---|---|---|
| `/hand/pose` (published) | `geometry_msgs/PoseStamped` | palm pose in the camera optical frame (x right, y down, z out of the lens); only while a hand is tracked |
| `/hand/pinch` (published) | `std_msgs/Float32` | thumb–index tip distance [m] |
| `/hand/confidence` (published) | `std_msgs/Float32` | MediaPipe hand score; 0 when no hand is visible |
| `/hand/image_annotated` (published) | `sensor_msgs/Image` | camera image with landmarks drawn |
| TF `hand_camera → hand_palm` | | the palm pose as a transform |

Palm frame: origin at the palm centre, x from the wrist towards the middle finger, y towards the
thumb side, z = x × y. The pose is not filtered here; smoothing happens in `teleop_mapper`.

### hand_teleop

`teleop_mapper` turns hand motion into tool velocities for Servo.

| Interface | Type | Content |
|---|---|---|
| `/hand/pose` (subscribed) | `geometry_msgs/PoseStamped` | hand pose from the tracker |
| TF `base_link → tool0` (read) | | current tool pose |
| `/servo_node/delta_twist_cmds` (published) | `geometry_msgs/TwistStamped` | tool velocity in `base_link`, sent only while engaged |
| `/teleop/engaged` (published, latched) | `std_msgs/Bool` | current state; late subscribers receive it too |
| `/teleop/set_engaged` (service server) | `std_srvs/SetBool` | `true` engages, `false` releases; engaging is refused with a reason if no hand is visible or the tool pose is unknown |
| `/servo_node/start_servo` (service client) | `std_srvs/Trigger` | called once at start-up |

`teleop_keyboard` is the clutch. It reads single key presses in its terminal: space asks
`teleop_mapper` for the opposite of the current state, q releases and quits. It only asks; the
mapper owns the state and reports it on `/teleop/engaged`. Any other node can engage the teleop
through the same service, for example a foot pedal or a gesture detector.

### workcell_description

The robot model, `urdf/workcell.urdf.xacro`: Universal Robots' UR5e model with our start pose
(`config/initial_positions.yaml`, elbow bent and tool pointing down). The default UR start pose has
the arm fully stretched, a singular pose from which Servo cannot move. The package also installs
UR's own `config/ur5e/` parameter files, because UR's MoveIt launch file looks for them in the
description package.

### workcell_bringup

- `launch/servo_sim.launch.py`: Gazebo, ros2_control, MoveIt, Servo and RViz, using UR's launch
  files with our robot model, the `forward_position_controller` that Servo writes to, and Gazebo's
  clock for every node.
- `launch/hand_teleop.launch.py`: the hand tracker (without its own RViz) and `teleop_mapper`.
- `servo_twist_test`: the scripted Servo test listed above.

## Configuration

### `src/hand_teleop/config/teleop_mapper.yaml`

| Parameter | Meaning |
|---|---|
| `scale` | robot displacement / hand displacement (2.0: 10 cm of hand gives 20 cm of tool) |
| `axis_map` | camera axes → robot axes for position, 3×3 written row by row (see below) |
| `rotation_map` | camera rotation axes → robot rotation axes, same layout |
| `control_orientation` | `false` gives position-only control; the tool keeps its orientation |
| `rotation_scale` | tool rotation angle / hand rotation angle |
| `filter_cutoff_hz`, `orientation_filter_cutoff_hz` | low-pass filters on the hand position and orientation: lower is smoother but responds later |
| `gain`, `angular_gain` | how strongly the tool is pulled towards its target: velocity per metre or radian of remaining error |
| `max_speed`, `max_angular_speed` | velocity limits sent to Servo |
| `workspace_min`, `workspace_max` | corners of the box in `base_link` the tool target is kept inside |
| `max_rotation_deg` | largest tool rotation away from its orientation at engage |
| `hand_timeout` | release when no hand pose has arrived for this long |
| `use_sim_time` | `true` in simulation: commands and TF use Gazebo's clock |

**Reading `axis_map`.** Each row is one robot axis (x, y, z of `base_link`); its three numbers say
how much of the hand's camera-frame x, y and z motion drives it. The camera faces you and its y
axis points down, so for example the row `[0, -1, 0]` for robot z means "hand up → tool up".
If one axis moves the wrong way, flip the sign in its row.

**Reading `rotation_map`.** Same layout, applied to the hand's rotation since engage. It differs
from `axis_map` in one row: your fingers point up or forward while the tool points down, so
pitching your fingertips down would otherwise tilt the tool the opposite way. The pitch row is
mirrored so that the tool tilts the way your fingertips do; roll and yaw follow the hand directly.

Python and YAML edits take effect when you restart `hand_teleop.launch.py`; no rebuild is needed
with `--symlink-install`.

### `src/hand_tracker/config/hand_tracker.yaml`

The main setting is `horizontal_fov_deg`, the assumed field of view of the webcam. A single camera
cannot measure distance directly; the tracker estimates it from the hand's size in the image, so
this value sets the distance scale. If a hand 50 cm from the camera reads clearly more or less than
0.5 m in `ros2 topic echo /hand/pose`, adjust it: a larger angle gives smaller distances. Write it
with a decimal point, e.g. `70.0`, because ROS keeps the parameter's type. Other settings select
the camera, image size, MediaPipe model and the preview window.

## How it works

1. **Hand tracking.** MediaPipe gives 21 hand landmarks twice: in pixels and as a metric 3D shape
   centred on the hand. solvePnP finds the placement of that shape in front of the camera that
   matches the pixels, which gives the hand's distance; the palm frame is built from the wrist and
   the four knuckles.
2. **Mapping.** At engage, `teleop_mapper` stores the hand pose and the tool pose. While engaged:
   `target = tool_ref + scale · axis_map · (hand − hand_ref)`, clamped to the workspace box, and
   the target orientation is the hand's rotation since engage, through `rotation_map`, applied to
   the tool's orientation at engage. Both are low-pass filtered first.
3. **Velocity.** Servo accepts velocities, so the mapper sends `gain · (target − tool)`, limited in
   speed, 50 times per second, and checks the real tool pose through TF on every cycle.
4. **Servo** converts the tool velocity into joint positions through the robot's Jacobian, slows down
   near singularities, joint limits and collisions, and stops the robot when commands stop arriving.

The hand tracker runs on the computer's clock and the robot side on Gazebo's clock. The mapper
measures the age of hand data with the computer's clock and stamps its commands with Gazebo's.

## Known limitations

- **Light.** Most laptop webcams lower their frame rate in dim light (about 20 Hz instead of 30).
  A lamp on your face restores 30 Hz and also helps detection.
- **Gripper.** No gripper yet. The pinch distance is published, but it is not reliable enough to
  drive one: the thumb hides the index tip, and turning the wrist changes the reading about as much
  as opening the fingers.
- **Hand orientation edge-on.** When the palm turns nearly side-on to the camera, the landmarks
  overlap and the orientation becomes unreliable. Re-engaging resets the reference.
- **Servo's safety.** Collision checking runs at a low rate and slows the robot rather than
  guaranteeing a distance. Near singularities Servo stops instead of steering around them.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `service "ros" is not running` | Start the container first: `docker compose up -d` |
| `cannot open display` / `Authorization required` | Run `./scripts/allow_x.sh` on your computer (needed after each login) |
| `could not select device driver "nvidia"` | Configure the NVIDIA Container Toolkit: `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker` |
| `glxinfo -B` in the container does not show the NVIDIA GPU | Gazebo renders slowly on the CPU; check the GPU setup above |
| `Cannot open camera /dev/video0` | Another program is using the webcam, or the device number is wrong: `v4l2-ctl --list-devices` |
| `Package '...' not found` | The shell is older than the last build: `source /ws/install/setup.bash` |
| `Servo is not running: start servo_sim.launch.py first` | Start shell 1 and wait for the robot to appear, then restart shell 2 |
| Space does nothing | Shell 3 must have keyboard focus: click into it |
| `Cannot engage: no hand visible` | The camera window says `no hand`: bring your hand into view, add light |
| Topics from the container not visible on your computer | The container uses `ROS_DOMAIN_ID=42` (see `.env`); export the same value outside |
| `no space left on device` during the build | Free disk space, run `docker builder prune`, build again |
