# URC Software

Software for the LUSI (Lehigh University) rover competing in the University Rover
Challenge (URC). The rover is driven from a **base station** laptop over the network; on
the rover, a **main computer** coordinates the arm and cameras while dedicated **Raspberry
Pis** drive the wheels and the arm hardware.

Everything is written as a set of [ROS 2 Humble](https://docs.ros.org/en/humble/) packages
(mostly C++) and is built and shipped as a single Docker image, so the same image runs on
the base station and on every on-rover computer — the command-line argument passed to the
container selects which nodes start.

> **New here? Start with [QUICKSTART.md](QUICKSTART.md).** It gets the software
> running on your laptop with no rover hardware (a navigation simulation, then the
> GUI) and shows the fast edit-build-run loop. If you're on Windows, set up
> [WSL 2 + Docker](docs/WSL_SETUP.md) first.

### Documentation map

| Document | Read it when |
|----------|--------------|
| [QUICKSTART.md](QUICKSTART.md) | You want to see the software run and make your first change |
| [docs/WSL_SETUP.md](docs/WSL_SETUP.md) | You're on Windows |
| This README | You need the architecture, topics, run modes, build, or deploy details |
| [docs/CPP_ROS2_PRIMER.md](docs/CPP_ROS2_PRIMER.md) | A C++ or ROS 2 construct in the code is unfamiliar |
| [CONTRIBUTING.md](CONTRIBUTING.md) | You're about to open a pull request (branching, commits, comment style) |
| [docs/DRIVETRAIN.md](docs/DRIVETRAIN.md) | You need physical rover values: geometry, motors, CAN IDs, gearing (estimates) |
| [AGENTS.md](AGENTS.md) | You're using an AI coding agent (it reads this file automatically) |

---

## Table of contents

- [System architecture](#system-architecture)
- [Topic map](#topic-map)
- [Repository layout](#repository-layout)
- [Prerequisites](#prerequisites)
- [Setup](#setup)
- [Building](#building)
- [Running](#running)
- [Deploying to the rover](#deploying-to-the-rover)
- [Package reference](#package-reference)
- [Message interfaces](#message-interfaces)
- [Shared code](#shared-code)
- [External libraries (submodules)](#external-libraries-submodules)
- [Documentation](#documentation)
- [Continuous integration](#continuous-integration)
- [Known integration issues](#known-integration-issues)
- [Housekeeping notes](#housekeeping-notes)

---

## System architecture

The system spans four computers. All of them run the same `urc_software` Docker image; the
entrypoint argument (`base_station`, `main_computer`, `driveline`, `arm`, …) decides which
ROS 2 launch file runs. See [`run_nodes.sh`](run_nodes.sh).

| Computer | Runs | Package | Responsibility |
|----------|------|---------|----------------|
| **Base station** (operator laptop) | `base_station` | `base_station_urc` | Operator GUI, joystick/SpaceMouse input, video display |
| **Main computer** (rover, `10.0.0.10`) | `main_computer` | `main_computer_urc` + `moveit_config_urc` | Arm motion planning (MoveIt), camera streaming, drive-command relay |
| **Driveline Pi** (rover, `10.0.0.20`) | `driveline` | `driveline_urc` | Wheel motor control over CAN |
| **Arm Pi** (rover) | `arm` | `arm_urc` | Arm joint motor control over CAN |

Nodes communicate over ROS 2 topics carrying the custom messages defined in
`cross_pkg_messages`. The high-level flow:

```
 Joystick / SpaceMouse
          │
          ▼
 ┌──────────────────┐   /roverDriveCommands (RoverComputerDriveCMD)
 │  base_station_urc│──────────────────────────────────────────────┐
 │  - JoyMapper     │   /armInputRaw (ArmInputRaw)                   │
 │  - SpaceMouse    │─────────────────────────────┐                 │
 │  - GroundStation │                              │                 │
 │    GUI           │◀── /video_stream/compressed  │                 │
 └──────────────────┘        (from rover cameras)  │                 │
                                                    ▼                 ▼
                                       ┌─────────────────────┐  ┌───────────────┐
                                       │   main_computer_urc │  │ driveline_urc │
                                       │  - MoveIt / Servo   │  │  - MotorCtr   │
                                       │  - DriveTrainManager│──│    (CAN →     │
                                       │  - VideoStreamer    │  │  SparkMax)    │
                                       └─────────┬───────────┘  └───────────────┘
                                                 │ /roverArmCommands
                                                 ▼
                                          ┌───────────────┐
                                          │    arm_urc    │
                                          │ - ArmMotorMgr │
                                          │  (CAN + GPIO) │
                                          └───────────────┘
```

Motor control on the rover uses **REV SparkMax** controllers on a CAN bus (via a Waveshare
2-channel CAN HAT on the Raspberry Pis); the CAN and PID logic lives in
[`src/shared_code`](src/shared_code).

Off the rover (a laptop, WSL, `hootl` mode), the CAN interfaces don't exist. The motor
nodes then log `CAN bus N (canN) unavailable` **once** and keep running in no-hardware
mode, ignoring motor output, so the rest of the system can still be tested.

---

## Topic map

Every connection between nodes is a ROS 2 topic. This is the full list of topics the
first-party code publishes or subscribes to (each source file's header repeats its own).

| Topic | Message type | Published by | Subscribed by |
|-------|--------------|--------------|---------------|
| `/joy0`, `/joy1` | `sensor_msgs/Joy` | `joy_node` ×2 (base station) | `JoyMapper` |
| `/cmd_vel` | `geometry_msgs/Twist` | `JoyMapper`; `WaypointFollower`; `BehaviorController` (only while driving) | `DriveTrainManager`; GUI Telemetry; `fake_gps_node` (sim) |
| `/roverDriveCommands` | `RoverComputerDriveCMD` | `DriveTrainManager` (main computer) | `MotorCtr_node` (driveline Pi); `LUSIVisionStreamer` |
| `/armInputRaw` | `ArmInputRaw` | `SpaceMouseMapper` (base station) | `ArmMotorManager` (gripper buttons); GUI Telemetry |
| `/delta_twist_cmds` | `geometry_msgs/TwistStamped` | `SpaceMouseMapper` | MoveIt Servo (`servo_node`, main computer) |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | MoveIt Servo | ros2_control `arm_controller` |
| `/roverArmCommands` | `RoverComputerArmCMD` | `MockArmHardware` plugin (main computer) | `ArmMotorManager` (arm Pi) |
| `/roverArmPos` | `RoverComputerArmCMD` | `ArmMotorManager` | `MockArmHardware` plugin |
| `/video_stream` | `sensor_msgs/Image` | `VideoStreamer` (main computer) | *nobody* (raw frames stay on the main computer) |
| `/video_stream/compressed` | `sensor_msgs/CompressedImage` | `VideoStreamer` (via image_transport; the `video_compress` relay is redundant) | `video_decompress` (base station) |
| `/video_stream/image_raw` | `sensor_msgs/Image` | `video_decompress` (base station) | GUI Video Stream panel; `LUSIVisionStreamer` |
| `/gps_data` | `GPSData` | `fake_gps_node` (sim only; no real GPS driver yet) | `WaypointFollower`; `LUSIVisionStreamer` |
| `/science/auger_speed`, `/science/platform_command`, `/science/soil_drop_angle`, `/science/chamber_lid_angle` | `Float32` / `String` | Web UI Science page | `science_node` (Science Pi) |
| `/science/weight_g`, `/science/soil/<name>` | `std_msgs/Float32` | `weight_sensor_node`, `soil_probe_node` (Science Pi) | Web UI; `science_recorder` |
| `/science/spectrometer/intensity` | `std_msgs/Float32MultiArray` | `spectrometer_node` (Science Pi) | Web UI; `science_recorder` |
| `/science/camera/image_raw` (+ `/compressed`) | `sensor_msgs/Image` (+ `CompressedImage`) | `camera_node` (Science Pi) | `web_video_server`; `science_recorder` (compressed) |
| `/science/stepper/move_steps`, `/science/stepper/move_degrees`, `/science/stepper/stop` | `Int32` / `Float32` / `Empty` | Operator (`ros2 topic pub`) | `stepper_node` (Science Pi) |
| `/science/stepper/position_steps`, `/science/stepper/moving` | `Int32` / `Bool` | `stepper_node` (Science Pi) | *nobody yet* |
| `/web_ui/save_snapshot`, `/web_ui/snapshot_status` | `std_msgs/String` | Web UI; `science_recorder` | `science_recorder`; Web UI |
| `/dcs_stage1/gps_data` | `GPSData` | Synthetic test input | `WaypointFollower` (opt-in Stage 1 mock launch) |
| `/dcs_stage1/joy0`, `/dcs_stage1/joy1` | `sensor_msgs/Joy` | Synthetic test input | `JoyMapper` (with `with_joystick:=true`) |
| `/dcs_stage1/manual_command` | `RoverDriveCommand2027` | `JoyMapper` (opt-in) or synthetic test input | Stage 1 mock arbiter |
| `/dcs_stage1/autonomy_cmd_vel` | `geometry_msgs/TwistStamped` | Synthetic test input | Standalone Stage 1 mock arbiter |
| `/dcs_stage1/waypoint_command` | `WaypointCommand` | Waypoint follower in opt-in waypoint launch | Stage 1 waypoint mock arbiter |
| `/drivetrain_2027/can_feedback` | `diagnostic_msgs/DiagnosticArray` | Standalone bus-0 observer (opt-in) | Diagnostic consumers |
| `/dcs_stage1/*` | various (see package README) | `drivetrain_2027_urc` (mock only) | `drivetrain_2027_urc` |
| `behavior_command` | `std_msgs/String` | *nobody yet* (speech recognizer planned) | `BehaviorController` |
| `person_position` | `geometry_msgs/Point` | *nobody yet* (person tracker planned) | `BehaviorController` |
| `motorVels` | `RoverComputerDriveCMD` | *nobody yet* | GUI Telemetry (wheel bars) |
| `manualArmControl` | `RoverComputerDriveCMD` | *nobody yet* | `LUSIVisionStreamer` |

Arm data path in one line: SpaceMouse → `SpaceMouseMapper` → `/delta_twist_cmds` → MoveIt
Servo → `arm_controller` → `MockArmHardware` (despite the name, the real bridge) →
`/roverArmCommands` → `ArmMotorManager` → CAN → SparkMax.

---

## Repository layout

```
urc_software/
├── Dockerfile                 # Multi-stage build of the urc_software image (ROS 2 Humble)
├── run_nodes.sh               # Container entrypoint; arg selects which nodes launch
├── Doxyfile                   # Doxygen configuration (API docs)
├── softwareUpdate/
│   ├── dockerBuild.sh         # Builds the image + compiles the ROS workspace inside it
│   └── urc_deploy.py          # rsync + remote Docker build + systemd restart on the rover
├── src/
│   ├── base_station_urc/      # Operator-side GUI, input mapping, video receiver
│   ├── main_computer_urc/     # Arm MoveIt stack, drive relay, camera streaming
│   ├── driveline_urc/         # Wheel motor controller (Raspberry Pi)
│   ├── arm_urc/               # Arm motor controller (Raspberry Pi)
│   ├── moveit_config_urc/     # MoveIt Setup Assistant output for the 2-DOF arm
│   ├── navigation_urc/        # GNSS waypoint following and navigation testing
│   ├── voice_commands_urc/    # Voice-command behavior state machine (stay/come/follow/fetch)
│   ├── science_urc/           # Science Module nodes (Science Raspberry Pi) and standalone scripts
│   ├── web_ui_urc/            # Browser interface (Drive and Science pages) served from the base station
│   ├── drivetrain_2027_urc/   # 2027 4-wheel drivetrain: mock arbitration and standalone receive-only CAN observer
│   ├── rover_sim_urc/         # Gazebo simulation of the 2027 rover (opt-in; needs Gazebo)
│   ├── cross_pkg_messages_urc/# Custom ROS 2 message definitions (package: cross_pkg_messages)
│   ├── shared_code/           # CAN driver, SparkMax, PID, MotorManager (shared by rover pkgs)
│   └── slidar_ros2/           # Slamtec LiDAR driver (git submodule)
├── libs/                      # Third-party libraries (git submodules) — see below
└── urcAssets/                 # Runtime image assets (e.g. GUI "no downlink" placeholder)
```

> **Note:** the folder `src/cross_pkg_messages_urc/` defines a package whose ROS name is
> `cross_pkg_messages` (see its `CMakeLists.txt`/`package.xml`). Refer to it as
> `cross_pkg_messages` in launch files and dependencies.

---

## Prerequisites

- **Docker** (the workspace is built and run entirely inside containers; you do not need a
  local ROS 2 install).
- **git** with submodule support.
- An **X11** display server if you want to see the GUI or RViz (Linux desktop, or an X
  server on Windows/macOS).
- Tested on **Ubuntu 22.04**, but any Linux distro with Docker should work.

> **On Windows?** Build and run through **WSL 2 + Docker** — see
> [WSL_SETUP.md](docs/WSL_SETUP.md). WSL can compile the workspace and run the
> GUI/simulation, but cannot exercise real rover hardware (CAN, GPIO, USB).

---

## Setup

1. Clone the repository, then initialize the submodules from the repo root:

   ```bash
   git submodule init
   git submodule update
   ```

   This pulls in the external libraries: the GUI (**ImGui**), Raspberry Pi GPIO access
   (**pigpio**), sockets (**sockpp**), the LiDAR driver (**sllidar_ros2**), and the Doxygen
   HTML theme (**doxygen-awesome-css**). See
   [External libraries](#external-libraries-submodules).

2. Build the Docker image (see below).

---

## Building

The build runs entirely in Docker. From the repo root:

```bash
./softwareUpdate/dockerBuild.sh
```

This script:

1. Builds the `urc_software_builder` image (the `Dockerfile`'s build stage, with all ROS 2 /
   OpenGL / OpenCV / MoveIt build dependencies).
2. Runs `colcon build --merge-install` inside that image, mounting the repo so the `build/`
   directory is cached on the host between builds. Packages are built in two passes so the
   generated messages are available first:
   - `cross_pkg_messages`
   - then `base_station_urc`, `main_computer_urc`, `driveline_urc`, `sllidar_ros2`,
     `moveit_config_urc`, `arm_urc`, `navigation_urc`, `voice_commands_urc`, `drivetrain_2027_urc`, `science_urc`, `web_ui_urc`
3. Builds the final runtime image, tagged both `urc_software` and
   `10.0.0.10:65000/urc_software` (the rover's local registry).

On success it prints **"Code compiled successfully!"** (exit code 0). A compile failure
prints **"Code did not compile!"** (exit code 2), and a failed image build prints
**"... image build failed!"** (exit code 1).

The first build downloads several GB and can take 30–60 minutes; later builds reuse the
cached builder image and the `build/` folder, so they take minutes. For an even faster
loop while editing one package, use the dev shell described in
[QUICKSTART.md](QUICKSTART.md#4-the-fast-edit-build-run-loop).

> **Clean build failing in `arm_urc` with `strip: libpigpio.so ... file truncated`?**
> Older versions of the build rebuilt pigpio inside `libs/pigpio` from two packages at
> once, which corrupts the library. That's fixed (pigpio now comes only from the Docker
> image), but a clone that ran the old build may still hold the bad file:
> `git -C libs/pigpio clean -xfd`, then rebuild.

---

## Running

Each computer is started by running the container with the appropriate mode argument.
`run_nodes.sh` (the image entrypoint) sources the workspace and dispatches on that argument:

| Mode | Launches | Needs a display? | Needs rover hardware? |
|------|----------|------------------|-----------------------|
| `nav_sim` | `navigation_urc` waypoint follower + simulated GPS | No | No |
| `base_station` | `base_station_urc` (GUI + input mappers + video receiver) | Yes | No (joysticks/SpaceMouse optional) |
| `hootl` | Hardware-out-of-the-loop: base station **+** main computer **+** driveline on one machine | Yes | No |
| `rviz` | `main_computer_urc` RViz-only visualization launch | Yes | No |
| `main_computer` | `main_computer_urc` (MoveIt/servo, drive relay, video streamer) | For RViz | Cameras |
| `driveline` | `driveline_urc` (wheel motor controller) | No | CAN HAT + motors |
| `arm` | `arm_urc` (arm motor controller) | No | CAN HAT + motors |
| `science` | `science_urc`: Science Module motors, soil probe, weight, spectrometer, camera (in the full image; on the Science Pi use the smaller `urc_science` image instead, see `science_urc` below) | No | Science Pi devices; `sudo pigpiod` on the Pi first |
| `web_ui` | `web_ui_urc`: browser interface at `http://<base-station-ip>:8000` (Steam Deck or laptop) | No | No |
| `manual` | An interactive `bash` shell in the container (run with `-it`) | No | No |

Convenience wrappers under each package's `launch/launchScript.sh` run the correct
`docker run` command (device passthrough, host networking, `DISPLAY`, etc.):

```bash
# Hardware-free navigation simulation (the quickest way to see something work)
./src/navigation_urc/launch/launchScript.sh

# Base station (operator laptop)
./src/base_station_urc/launch/launchScript.sh

# Rover main computer
./src/main_computer_urc/launch/launchScript.sh

# Driveline / arm Raspberry Pis
./src/driveline_urc/launch/launchScript.sh
./src/arm_urc/launch/launchScript.sh

# Everything except the arm on one machine, no hardware needed
docker run --rm -it --net=host --ipc=host --pid=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix urc_software hootl
```

Without hardware, expect a few one-time warnings rather than crashes: the motor nodes log
`CAN bus N (canN) unavailable`, `SpaceMouseMapper` reports no SpaceMouse, and
`VideoStreamer` warns `No frame data` every few seconds. In `hootl` mode the GUI shows a
flashing "Hardware out of the loop test" banner.

### X11 / GUI on Linux

Once per boot, allow local containers to draw on your display:

```bash
xhost +local:
```

Then launch the base station as above. The GUI (ImGui + GLFW) and RViz both need this.
(Avoid plain `xhost +`, which lets any machine on the network draw on your screen.)
Under WSL, see [docs/WSL_SETUP.md](docs/WSL_SETUP.md#4-run-the-gui--simulation).

---

## Deploying to the rover

`softwareUpdate/urc_deploy.py` automates pushing code to the rover, rebuilding, and
restarting the on-rover software. It uses SSH/`rsync` to the main computer (`10.0.0.10`) and
the driveline Pi (`10.0.0.20`), and restarts the `lusi-software.service` systemd unit on
each.

```bash
# Full deploy (default when no flags are given): sync + remote build/push + restart
python3 ./softwareUpdate/urc_deploy.py

# Individual stages (each flag runs exactly what's listed)
python3 ./softwareUpdate/urc_deploy.py --rsync    # sync files only
python3 ./softwareUpdate/urc_deploy.py --docker   # sync + remote Docker build + registry push
python3 ./softwareUpdate/urc_deploy.py --deploy   # ONLY restart the systemd service (no sync, no build)
python3 ./softwareUpdate/urc_deploy.py --help
```

If the remote build fails, the script stops and does **not** restart the rover software,
so the rover keeps running the last good image.

Requires Python with `paramiko` installed on the machine running the deploy, `rsync`, and a
connection to the rover network. Host IPs and credentials are defined at the top of the
script (and are readable by anyone with repo access).

---

## Package reference

### `base_station_urc`
Runs on the operator's laptop. Executables (see its `CMakeLists.txt`):

- **`GroundStationGUI`** — the ImGui/GLFW operator interface (`src/gui`). Composed of
  panels: COMS status, telemetry, system control, and video view. Displays the rover camera
  feed and rover state.
- **`JoyMapper_node`** — combines the drive axes from `/joy0` and `/joy1` into `/cmd_vel`
  while both inputs are valid and fresh. After an input expires or becomes invalid, it
  publishes one zero request and waits for fresh, centered input from both joysticks.
  The 250 ms input timeout is a software setting pending validation with the field controller.
- **`SpaceMouseMapper_node`** — maps a 3D SpaceMouse into arm end-effector input
  (`/armInputRaw`).
- **`LUSIVisionStreamer_node`** — telemetry/video streaming helper built on `sockpp`.
- **`ArmCommandEncoder_node`** — MoveIt Servo–based arm command encoder (built and
  installed; **not currently wired into `base_station_launch.py`** — see
  [Housekeeping notes](#housekeeping-notes)).

Launch: `launch/base_station_launch.py` also starts two `joy` driver nodes and an
`image_transport republish` node to decompress the incoming video stream.

### `main_computer_urc`
Runs on the rover's main computer. Executables:

- **`DriveTrainManager_node`** — converts high-level `Twist` drive input into per-side wheel
  velocities and republishes `RoverComputerDriveCMD` for the driveline Pi.
- **`VideoStreamer_node`** — captures camera frames (OpenCV) and publishes them over
  `image_transport`.
- **`StatusLED_node`** — rover status-light controller (built and installed; **currently a
  stub and commented out of the launch file** — see [Housekeeping notes](#housekeeping-notes)).
- **`MockArmHardware`** (`mock_arm_hw`) — a `ros2_control` `SystemInterface` plugin
  (`plugin.xml`) used as the arm's hardware interface in the URDF, exercised via the MoveIt
  stack. This plugin **is** referenced by `description/robot.ros2_control.xacro`.

Launch: `launch/main_computer_launch.py` brings up the full MoveIt stack (move_group,
controller manager, joint-state broadcaster, arm controller, MoveIt Servo), RViz, the video
pipeline, and the drive manager. `launch/rviz_gui_launch.py` is the visualization-only
variant. `description/` holds the robot URDF/xacro, ros2_control, and RViz config; `config/`
holds the servo simulation config.

### `driveline_urc`
Runs on the driveline Raspberry Pi. Single executable **`MotorCtr_node`**, which subscribes
to `/roverDriveCommands` and drives six wheel motors (three per side) as **SparkMax**
controllers over CAN, using the shared `MotorManager`/`CANDriver` code. Links `pigpio` for
Pi hardware access.

### `arm_urc`
Runs on the arm Raspberry Pi. Single executable **`ArmMotorManager`**, which subscribes to
`/roverArmCommands` and `/armInputRaw`, drives the arm joint motors over CAN (shared
`MotorManager`), and publishes measured joint positions on `/roverArmPos`. Links `pigpio`.

### `moveit_config_urc`
MoveIt Setup Assistant output for the 2-DOF arm: SRDF, kinematics, joint limits, controller
configs, RViz config, and the `demo`/`move_group`/`moveit_rviz`/`spawn_controllers`/etc.
launch files. Consumed by `main_computer_urc`'s launch file. Not a code package — it just
installs config and launch files.

### `navigation_urc`

Autonomous navigation package currently implementing GNSS waypoint following.

- **`WaypointFollower_node`** — subscribes to `gps_data`, calculates the distance and bearing to a configured GNSS target, and publishes velocity commands on `cmd_vel`.
- **`fake_gps_node.py`** — simulates GPS movement from `cmd_vel` commands so the waypoint follower can be tested without rover hardware.

Pass both `target_lat` and `target_lon` to the real navigation launch. The simulator provides its own
demo waypoint. To retarget a running follower, send both coordinates in one
`set_parameters_atomically` request. The follower publishes zero velocity without a valid waypoint,
a positive arrival radius, or a usable GPS fix less than 500 ms old. A newer valid fix allows the
follower to resume producing motion requests. The GPS publisher must stamp fixes in the follower's
ROS clock domain and use the simulator convention `status=1` for a valid fix.

Launch files:

- `launch/navigation_sim_launch.py` — fake GPS + waypoint follower, the hardware-free simulation (run mode `nav_sim`)
- `launch/navigation_launch.py` — the waypoint follower alone, for use with a real GPS publishing `/gps_data`

On the rover, the follower's turn commands don't reach the wheels yet; see
[Known integration issues](#known-integration-issues).

### `voice_commands_urc`

Python package with one node, **`behavior_controller`**: a state machine for the Autonomy
mission's astronaut-assistance tasks (design: [docs/state_machine_design_plan.png](docs/state_machine_design_plan.png)).

- Reads a command (`stay`, `come`, `follow`, `fetch`) from `behavior_command` and the person's
  position from `person_position`, and drives toward the person on `cmd_vel`.
- Publishes on `cmd_vel` only while driving, plus one stop message, so it doesn't override
  manual driving. Turns use `angular.y` in deg/s, matching `DriveTrainManager`.
- `fetch` and `give` are not implemented yet, and nothing publishes its input topics yet.
  No run mode starts it; use `ros2 run voice_commands_urc behavior_controller`.

### `science_urc`

Runs on the Science Raspberry Pi. Six nodes:
`science_node` (auger, platform, soil dropper, chamber lid; the auger and platform stop if commands
stop for 2 s), `soil_probe_node` (7 values over RS-485, retries failed reads), `weight_sensor_node`,
`spectrometer_node` (raw intensity per pixel), `camera_node` (raw and JPEG images), and
`stepper_node` (one stepper motor on an A4988 driver). The
standalone tools in `scripts/` (spectrometer calibration, camera capture, motor CLI) are not ROS nodes.

**Running it on the Science Pi.** The Pi uses its own small image, `urc_science`, which installs only
the Science dependencies (ROS 2 base, serial, OpenCV, NumPy, `RPi.GPIO`, `hx711`, pigpio) and builds only
this package. Clone the whole repo on the Pi, then:

```bash
./softwareUpdate/scienceBuild.sh                               # builds urc_science (fetches only the pigpio submodule)
./src/science_urc/launch/launchScript.sh                       # starts pigpiod and all six nodes
./src/science_urc/launch/launchScript.sh spectrometer_node     # or only one node (any *_node name)
```

The image is defined in `src/science_urc/docker/Dockerfile`; CI builds it for arm64 on every PR.
The launcher shares the Pi's `/dev` with the container, so `/dev/serial0` and USB cameras plugged in
after start are visible. A node whose device is missing exits; the others keep running.

Bench checks while a node runs (from a second SSH session):

```bash
# Message rate of a topic (spectrometer should be about 10 Hz)
docker exec urc_science bash -c 'source /opt/ros/humble/setup.bash && timeout 5 ros2 topic hz /science/spectrometer/intensity'
# Live text bar chart of the spectrum (Ctrl+C to stop)
docker exec -it urc_science bash -c 'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && ros2 run science_urc spectrometer_live'
```

`spectrometer_node` opens the camera the way `scripts/Spectrometer.py` does: V4L2 by `/dev/video<N>`
path at 800x600, 30 fps (parameters `device`, `frame_width`, `frame_height`, `fps`, `sample_rate`).
It averages the middle 3 rows of each frame, so the spectrum band must cross the middle of the
image; wavelength calibration exists only in `scripts/Spectrometer.py`.

`stepper_node` drives one stepper motor through a Pololu A4988 driver: STEP on GPIO 20 (pin 38),
DIR on GPIO 21 (pin 40), EN on GPIO 16 (pin 36), driver logic on the Pi's 3.3 V and GND, and
RST jumpered to SLP. Moves are relative and the position counts from 0 at startup (no homing).
Set the A4988 current limit before the first run (1 A is VREF 0.54 V on boards with 0.068 ohm
sense resistors). Parameters: `stepper_name`, `step_pin`, `dir_pin`, `enable_pin` (-1 if not
wired), `steps_per_revolution`, `steps_per_second`, `max_steps_per_second`, `disable_when_idle`.

```bash
ros2 topic pub --once /science/stepper/move_degrees std_msgs/msg/Float32 "{data: 90.0}"
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: -200}"
ros2 topic pub --once /science/stepper/stop std_msgs/msg/Empty "{}"
```

Full bench procedure (wiring, current limit, staged tests, troubleshooting, results log):
[docs/STEPPER_TESTING.md](docs/STEPPER_TESTING.md).

### `web_ui_urc`

Browser interface for the base station (run mode `web_ui`, launcher `launch/launchScript.sh`). Open
`http://<base-station-ip>:8000` from a Steam Deck or laptop on the rover network. The **Drive** page is
view only (rover camera, drive command, wheel speeds, GPS). The **Science** page shows the Science
camera, sensor readings, and the raw spectrum, and controls the Science Module: the auger and
platform run only while their button is held. "Save snapshot" writes to
`ground_station_volume/science_data/` on the base station. The launch file also starts
`rosbridge_server` (port 9090) and `web_video_server` (port 8080). The page only shows topics that
already exist in the code; add a reading by subscribing to its topic in `web/app.js`.

### `drivetrain_2027_urc`

Stage 1 of the 2027 drivetrain (4 driven wheels, front-wheel steering): manual/autonomy mode
arbitration, skid-steer kinematics, and fault latching, verified against **mock feedback only**.
It has no CAN backend and never commands hardware; all topics are under `/dcs_stage1`.
The opt-in `stage1_waypoint_mock.launch.py` connects a source-stamped waypoint follower to this
arbiter using synthetic GPS and mock feedback. Add `with_joystick:=true` to connect JoyMapper
using synthetic joystick input and mock wheel requests.
Interfaces, safety policy, and test commands are in
[src/drivetrain_2027_urc/README.md](src/drivetrain_2027_urc/README.md). It uses `WaypointCommand`,
`RoverDriveCommand2027`, and the `SetDriveMode2027` service from `cross_pkg_messages`.

### `rover_sim_urc`

Gazebo models, controllers, and launch tests for the 2027 rover. Not in `dockerBuild.sh` (the
image has no Gazebo); see [src/rover_sim_urc/README.md](src/rover_sim_urc/README.md).

### `cross_pkg_messages` (folder `cross_pkg_messages_urc`)
Defines the custom ROS 2 messages shared across packages. See
[Message interfaces](#message-interfaces).

---

## Message interfaces

Defined in `src/cross_pkg_messages_urc/msg`:

| Message | Purpose | Key fields |
|---------|---------|-----------|
| **`RoverComputerDriveCMD`** | Per-wheel speeds, main computer → driveline Pi | `cmd_l` / `cmd_r` (x/y/z = front/middle/back), wheel angular velocity in **rad/s** |
| **`RoverComputerArmCMD`** | Arm joint targets (`/roverArmCommands`) and measured positions (`/roverArmPos`) | `cmd_b` (base), `cmd_s` (shoulder), `cmd_e` (elbow), `cmd_w` (wrists 1–3), all in **radians** |
| **`ArmInputRaw`** | Raw operator arm input (SpaceMouse) | `linear_input`, `angular_input` (each in [-1, 1]), `left_btn`/`right_btn` (nonzero while held) |
| **`WaypointCommand`** | Stage 1 mock waypoint decision | Stamped velocity and GPS fix interval (zero when unavailable) |
| **`GPSData`** | GPS fix | `status`, `lla` (x = latitude, y = longitude, z = altitude), `speed`, `course` (compass degrees), `sats`, `lla_acc` |

Each `.msg` file's header comment lists who publishes and subscribes to it.

---

## Shared code

`src/shared_code` is compiled into the rover-side packages (arm and driveline) via
`file(GLOB ...)` in their `CMakeLists.txt`:

- **`CANDriver` / `SparkMax`** (`CANDriver.h/.cpp`) — CAN bus communication for REV SparkMax
  motor controllers (designed for the Waveshare 2-channel Raspberry Pi CAN HAT).
- **`MotorManager`** (`MotorManager.h/.cpp`) — abstract base managing a set of motors,
  heartbeats, loss-of-signal timeout, and read/write ticks. Subclassed by
  `DriveTrainMotorManager` (driveline) and `ArmMotorManager` (arm).
- **`pid`** (`pid.h/.cpp`) — PID controller used for closed-loop motor control.
- **`Limits.h`**, **`Logger.h`** — helpers.

---

## External libraries (submodules)

Declared in `.gitmodules`:

| Submodule | Path | Used for |
|-----------|------|----------|
| **ImGui** (docking branch) | `libs/imgui` | Base-station GUI |
| **pigpio** | `libs/pigpio` | Raspberry Pi GPIO access (arm/driveline) |
| **sockpp** | `libs/sockpp` | Sockets for the vision streamer |
| **doxygen-awesome-css** | `libs/doxygen-awesome-css` | Doxygen HTML theme |
| **sllidar_ros2** | `src/slidar_ros2` | Slamtec LiDAR ROS 2 driver |

---

## Documentation

API documentation is generated with **Doxygen** using [`Doxyfile`](Doxyfile) (styled with
doxygen-awesome-css). It excludes the LiDAR submodule, `moveit_config_urc`, and the
`cs_libguarded` vendored headers. To generate locally:

```bash
doxygen Doxyfile      # output written to docs/html/
```

The `Deploy Doxygen to Github Pages` workflow publishes these docs to GitHub Pages on every
push to `main`.

---

## Continuous integration

Two GitHub Actions workflows (`.github/workflows/`):

- **`docker-image-ci.yml`** — on pushes to `main` and all pull requests, checks out
  submodules and runs `./softwareUpdate/dockerBuild.sh` to verify the whole workspace still
  compiles.
- **`github_pages_doxygen_deploy.yaml`** — builds and deploys the Doxygen docs to GitHub
  Pages on pushes to `main`.

---

## Contributing

Code style, comment conventions, and file-structure guidelines live in
[CONTRIBUTING.md](CONTRIBUTING.md). Formatting is enforced by
[`.clang-format`](.clang-format) and [`.editorconfig`](.editorconfig).

## Known integration issues

Found while documenting the code. None of these crash anything, but each one means two
parts of the system don't fully work together yet. They make good first tasks; each is
also noted in the relevant source file.

1. **Navigation can't steer the real rover.** `JoyMapper` and `DriveTrainManager` treat
   +Y as "up" and steer with `angular.y` in **deg/s**. `WaypointFollower` follows the ROS
   standard (REP 103: +Z up) and steers with `angular.z` in **rad/s**. On the rover,
   `DriveTrainManager` therefore ignores the follower's turn commands. Pick one
   convention (the ROS standard is the usual choice) and update all three nodes together.
2. **No real GPS driver.** Only the simulator publishes `/gps_data`.
3. **GUI wheel bars stay at zero.** The Telemetry panel listens on `motorVels`, which
   nothing publishes (`DriveTrainMotorManager` declares `wheelVelPub` but never creates it).
4. **Front/back wheel order mismatch.** `DriveTrainMotorManager` orders the right-side motors
   back-to-front but applies `cmd_r.x` (defined as right *front*) to the right *back* motor.
   Harmless while every wheel on a side gets the same speed.
5. **System Control panel stubs.** "Motor Freeze" and "Deploy Code" do nothing, "Reboot"
   calls a script that isn't in this repo, and the `/op_mode` / `/lusi_vision_mode`
   parameters live on the panel's own node, so no other node sees them.
6. **The driveline never reads its own encoder feedback.** `MotorManager::tick()` only reads
   CAN bus 1 (the arm's bus), so on the driveline (bus 0) no feedback is parsed.

## Housekeeping notes

During documentation the following **dead/outdated items were removed** from the tree:

- `src/arm_urc/plugin.xml` and `src/driveline_urc/plugin.xml` — `ros2_control` plugin
  descriptors for `arm_urc/ArmHardware` and `driveline_urc/DrivelineHardware`. Neither class
  exists in the source, neither library was built or installed, and no URDF/xacro referenced
  them. (The **only** live hardware plugin is `main_computer_urc/MockArmHardware`, which is
  kept.)
- `src/driveline_urc/src/StepperDriver.{h,cpp}` — an older stepper-motor driver, never
  instantiated. The driveline now drives SparkMax motors over CAN via `MotorManager`.
- Stale build references in `src/arm_urc/CMakeLists.txt` (a dead `ARM_URC_HW_SRC` variable
  pointing at a non-existent `src/ArmHardware.cpp`, plus commented-out `plugin.xml` install).
- The `ground_input` case in `run_nodes.sh`, which launched a non-existent
  `ground_input_urc` package.

The following are **built but not currently active** and were left in place (they are
coherent, potentially in-progress features rather than clearly abandoned code) — revisit if
you want to trim further:

- **`ArmCommandEncoder_node`** (`base_station_urc`) — built and installed, but not included
  in any launch file.
- **`StatusLED_node`** (`main_computer_urc`) — built and installed, but currently a stub and
  commented out of `main_computer_launch.py`.
- **`SoftwareDebugPanel`** (`base_station_urc` GUI) — compiled and `#include`d in
  `guiMain.cpp`, but not added to the active panel list.
