# UR5e hand teleoperation in Gazebo

Teleoperate a simulated Universal Robots UR5e and its gripper with your bare hands, tracked by a
laptop webcam. Each hand has its own job:

- **Left hand: the clutch.** A closed fist engages the robot, an open palm releases it.
- **Right hand: the robot.** While engaged, the tool follows the hand, and pinching thumb and index
  finger closes the gripper.

MediaPipe finds the hands and recognises their gestures in each camera frame, a teleoperation node
turns the right hand's motion into tool velocities, and MoveIt Servo turns those into joint commands
for the robot in Gazebo.

https://github.com/user-attachments/assets/7e1e8175-8467-43d7-b02e-413bffd8c48c

Everything runs in one Docker container: ROS 2 Humble, Gazebo Fortress, the Universal Robots
packages, a Robotiq 2F-85 gripper model, MoveIt 2 and MediaPipe.

```
                          webcam
                            │
                            ▼
                       hand_tracker
       ┌────────────────────┼─────────────────────┐
  /hand/gesture         /hand/pose           /hand/pinch
   (left hand)         (right hand)          (right hand)
       ▼                    ▼                     ▼
 gesture_clutch ──────▶ teleop_mapper ──────▶ pinch_gripper
        /teleop/set_engaged │  /teleop/engaged    │
                            │                     │ /gripper_controller/commands
  /servo_node/delta_twist_cmds                    ▼
                            ▼              gripper_controller
                      MoveIt Servo                │
                            ▼                     │
               forward_position_controller        │
                            └────────┬────────────┘
                                     ▼
                       UR5e + Robotiq 2F-85 in Gazebo
```

`/teleop/engaged` also goes back to `gesture_clutch` and to `hand_tracker`, which shows the state in
the camera window.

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
  hand_tracker/         webcam → right-hand pose and pinch, left-hand gesture
  hand_teleop/          teleop_mapper (hand → tool velocity), gesture_clutch, pinch_gripper, teleop_keyboard
  workcell_description/ robot model: UR5e with a non-singular start pose and a Robotiq 2F-85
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

Open two shells in the container and start, in this order:

| Shell | Command | What appears |
|---|---|---|
| 1 | `ros2 launch workcell_bringup servo_sim.launch.py` | Gazebo and RViz with the UR5e, elbow bent, tool pointing down, gripper closed |
| 2 | `ros2 launch workcell_bringup hand_teleop.launch.py` | the hand-tracker camera window; the log shows `Servo started: True` |

Wait for the robot to appear in Gazebo before starting shell 2. Then, with both hands in view of the
webcam:

1. **Check the tracking.** The first line of the camera window shows the left hand's gesture and the
   right hand's distance and pinch. It is green while the right hand is tracked.
2. **Engage.** Keep the right hand visible and close the left fist for half a second. The window shows
   `ENGAGED` with a green border. The gripper opens unless you are pinching.
3. **Move.** Move and turn the right hand: the tool follows. The left hand can leave the image.
4. **Grasp.** Pinch thumb and index finger to close the gripper, open them to open it.
5. **Release.** Open the left palm for half a second. The window shows `RELEASED` with a red border.
   The arm stops and the gripper stays as it was.
6. **Quit** with Ctrl+C in shells 2 and 1.

Two things to watch:

- **A relaxed left hand can release the robot**, because it looks like an open palm. Keep it closed or
  out of view while you work.
- **Pinch before you re-engage while holding an object.** If your fingers are open, the gripper opens
  and drops it.

Control is **relative**: at the moment you engage, the node remembers where your hand and the tool
are, and from then on the tool moves by your hand's motion since that moment. Engaging never
makes the robot jump. To reach further, release, bring your hand back and engage again.

The robot also releases by itself when the right hand is lost for a moment, and does not re-engage on
its own. If engaging is refused because the right hand was not visible, open the left fist and close
it again.

The default mapping assumes you **face the robot**: moving your hand towards the camera moves the
tool towards the robot base, to your right moves it to your right, and up moves it up. Turn the 3D
view in Gazebo or RViz to look at the robot from the front so that the screen matches.

### Other things to run

| Command | Use |
|---|---|
| `ros2 launch hand_tracker hand_tracker.launch.py` | hand tracking alone, with its own RViz showing the camera image and the palm frame |
| `ros2 run hand_teleop teleop_keyboard` | engages and releases with the space bar, as an alternative to the left hand; q releases and quits |
| `ros2 run tf2_ros tf2_echo base_link tool0` | prints the tool pose once per second |
| `ros2 topic pub --once /gripper_controller/commands std_msgs/msg/Float64MultiArray "{data: [0.7]}"` | closes the gripper without the hand; `0.0` opens it (release the teleop first) |
| `ros2 run workcell_bringup servo_twist_test` | with shell 1 running and Servo started, moves the tool 10 cm up and back, then 10 cm along x and back: checks the Servo path without the hand |
| `ros2 service call /servo_node/start_servo std_srvs/srv/Trigger {}` | starts Servo by hand (`teleop_mapper` does this on its own) |
| `ros2 service call /teleop/set_engaged std_srvs/srv/SetBool "{data: true}"` | engages without a gesture; `false` releases |

## Packages, nodes and interfaces

### hand_tracker

`hand_tracker_node` reads the webcam with OpenCV and runs MediaPipe's Gesture Recognizer on every
frame, for up to two hands. The model file is in `models/`. From the right hand's 21 landmarks it
recovers the palm pose in metres, using the camera model and solvePnP between MediaPipe's pixel and
metric landmarks. From the left hand it only takes the gesture. If both hands get the same label in a
frame, that frame is ignored, because one of the two labels must be wrong.

| Interface | Type | Content |
|---|---|---|
| `/hand/pose` (published) | `geometry_msgs/PoseStamped` | right palm pose in the camera optical frame (x right, y down, z out of the lens); only while the right hand is tracked |
| `/hand/pinch` (published) | `std_msgs/Float32` | right thumb–index tip distance [m], measured in the image and scaled by the hand's distance; only while the right hand is tracked |
| `/hand/confidence` (published) | `std_msgs/Float32` | MediaPipe score of the right hand; 0 when it is not visible |
| `/hand/gesture` (published) | `std_msgs/String` | left-hand gesture, e.g. `Closed_Fist` or `Open_Palm`; `None` when there is no left hand or the score is too low |
| `/hand/image_annotated` (published) | `sensor_msgs/Image` | camera image with the landmarks and the teleop state drawn |
| `/teleop/engaged` (subscribed) | `std_msgs/Bool` | state shown in the image; nothing is shown until `teleop_mapper` has started |
| TF `hand_camera → hand_palm` | | the right palm pose as a transform |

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

`gesture_clutch` engages and releases. When the left hand holds a fist or an open palm for `hold_time`,
it calls `/teleop/set_engaged`. It only asks: the mapper owns the state and reports it on
`/teleop/engaged`. Any other node can engage the teleop through the same service, for example a foot
pedal. `teleop_keyboard` does the same from the keyboard.

| Interface | Type | Content |
|---|---|---|
| `/hand/gesture` (subscribed) | `std_msgs/String` | left-hand gesture |
| `/teleop/engaged` (subscribed) | `std_msgs/Bool` | current state |
| `/teleop/set_engaged` (service client) | `std_srvs/SetBool` | engage or release request |

`pinch_gripper` opens and closes the gripper while the teleop is engaged. It closes below one pinch
distance and opens above a larger one; in between nothing changes, so a noisy reading cannot make the
gripper chatter. While released it sends nothing and the gripper keeps its state.

| Interface | Type | Content |
|---|---|---|
| `/hand/pinch` (subscribed) | `std_msgs/Float32` | right-hand pinch distance [m] |
| `/teleop/engaged` (subscribed) | `std_msgs/Bool` | current state |
| `/gripper_controller/commands` (published) | `std_msgs/Float64MultiArray` | position of the gripper's driven joint [rad]: 0.0 open, about 0.8 fully closed |

### workcell_description

- `urdf/workcell.urdf.xacro`: Universal Robots' UR5e model with our start pose and a Robotiq 2F-85
  gripper on the tool flange. One finger joint is commanded and the others copy it.
- `config/initial_positions.yaml`: the start pose, elbow bent and tool pointing down. The default UR
  start pose has the arm fully stretched, a singular pose from which Servo cannot move.
- `config/gripper_controller.yaml`: the joint driven by `gripper_controller`.
- `srdf/workcell.srdf.xacro`: UR's MoveIt description plus the pairs of gripper parts that may touch.
  Without them Servo sees a permanent collision and refuses to move the arm. Avoid a colon followed by
  a space in this file: the launch file reads it as YAML and fails.

The package also installs UR's own `config/ur5e/` parameter files, because UR's MoveIt launch file
looks for them in the description package.

### workcell_bringup

- `launch/servo_sim.launch.py`: Gazebo, ros2_control, MoveIt, Servo and RViz, using UR's launch
  files with our robot model, the `forward_position_controller` that Servo writes to, and Gazebo's
  clock for every node. It also starts the `gripper_controller`.
- `launch/hand_teleop.launch.py`: the hand tracker (without its own RViz), `teleop_mapper`,
  `gesture_clutch` and `pinch_gripper`, each with its YAML file.
- `servo_twist_test`: the scripted Servo test listed above.

## Configuration

Every node reads its parameters from a YAML file. Edits to YAML and Python files take effect when you
restart `hand_teleop.launch.py`; no rebuild is needed with `--symlink-install`.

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

### `src/hand_teleop/config/gesture_clutch.yaml`

| Parameter | Meaning |
|---|---|
| `hold_time` | how long a gesture must be held before it acts [s] |
| `engage_gesture`, `release_gesture` | MediaPipe gesture names, `Closed_Fist` and `Open_Palm` by default |

### `src/hand_teleop/config/pinch_gripper.yaml`

| Parameter | Meaning |
|---|---|
| `close_threshold` | the gripper closes when the pinch is below this [m] |
| `open_threshold` | the gripper opens when the pinch is above this [m]; must be larger than `close_threshold` |
| `hold_time` | how long the pinch must stay past a threshold [s] |
| `open_position`, `closed_position` | finger joint positions sent to the gripper [rad] |

To choose the thresholds for your hand, read the pinch value in the camera window. `close_threshold`
goes a little above the largest value with your fingertips touching, also with the hand turned.
`open_threshold` goes clearly above that, and below your normal open value.

### `src/hand_tracker/config/hand_tracker.yaml`

The main setting is `horizontal_fov_deg`, the assumed field of view of the webcam. A single camera
cannot measure distance directly; the tracker estimates it from the hand's size in the image, so
this value sets the distance scale. If a hand 50 cm from the camera reads clearly more or less than
0.5 m in `ros2 topic echo /hand/pose`, adjust it: a larger angle gives smaller distances. Write it
with a decimal point, e.g. `70.0`, because ROS keeps the parameter's type. Other settings select
the camera, image size, MediaPipe's confidence limits, the lowest accepted gesture score
(`min_gesture_score`) and the preview window.

## How it works

1. **Hand tracking.** MediaPipe gives each hand's 21 landmarks twice: in pixels and as a metric 3D shape
   centred on the hand. solvePnP finds the placement of that shape in front of the camera that
   matches the pixels, which gives the hand's distance; the palm frame is built from the wrist and
   the four knuckles.
2. **Mapping.** At engage, `teleop_mapper` stores the right hand's pose and the tool pose. While engaged:
   `target = tool_ref + scale · axis_map · (hand − hand_ref)`, clamped to the workspace box, and
   the target orientation is the hand's rotation since engage, through `rotation_map`, applied to
   the tool's orientation at engage. Both are low-pass filtered first.
3. **Velocity.** Servo accepts velocities, so the mapper sends `gain · (target − tool)`, limited in
   speed, 50 times per second, and checks the real tool pose through TF on every cycle.
4. **Servo** converts the tool velocity into joint positions through the robot's Jacobian, slows down
   near singularities, joint limits and collisions, and stops the robot when commands stop arriving.
5. **Gripper.** The pinch is the distance between thumb and index tips in pixels, converted to metres
   with the hand's distance and the camera's focal length. `pinch_gripper` turns it into open or closed.

The hand tracker runs on the computer's clock and the robot side on Gazebo's clock. The mapper
measures the age of hand data with the computer's clock and stamps its commands with Gazebo's.

## Known limitations

- **Light.** Most laptop webcams lower their frame rate in dim light (about 20 Hz instead of 30).
  A lamp on your face restores 30 Hz and also helps detection.
- **Pinch along the line of sight.** The pinch is measured in the image, so a thumb directly behind the
  index finger looks like a pinch even when the fingers are apart. Keep them side by side as seen from
  the camera.
- **Nothing to grasp yet.** The gripper opens and closes, but the world has no objects, so holding one
  has not been tested.
- **The gripper is open or closed.** There is no partial opening and no force control.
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
| The fist does not engage | The window must show `left: Closed_Fist` for the whole `hold_time`, and the right hand must be visible; add light if the gesture flickers |
| `Mapper refused: ... no hand visible` | Bring the right hand into view, then open the left fist and close it again |
| The left hand moves the robot and the right one engages | The labels are swapped: exchange `'left'` and `'right'` in the `side = ...` line of `hand_tracker_node.py` |
| The gripper opens or closes by itself | Adjust the thresholds in `pinch_gripper.yaml` (see Configuration) |
| `Halting for collision!` and the arm does not move | Servo did not load `workcell.srdf.xacro`: rebuild and restart shell 1 |
| `teleop_keyboard`: space does nothing | Its shell must have keyboard focus: click into it |
| Topics from the container not visible on your computer | The container uses `ROS_DOMAIN_ID=42` (see `.env`); export the same value outside |
| `no space left on device` during the build | Free disk space outside Docker and build again. `docker builder prune` also frees some, but the next build may download everything again |
