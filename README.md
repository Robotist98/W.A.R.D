# W.A.R.D. — Wide-Area Reactive Defense

**W.A.R.D.** is a modular **airsoft base platform** designed to support interchangeable **M4-style replicas** using a standard **rail mounting system**.  
The project focuses on **mounting, stability, and modularity**, not weapon modification.

## Overview

- Base frame for airsoft applications
- Rail-based interface for swapping M4 platforms
- Designed for testing, training, and hobby use
- Emphasis on mechanical compatibility and safety

## Key Features

- Standard rail mounting (Picatinny-style)
- Quick platform swap capability
- Rigid, modular frame design
- Expandable for sensors, controls, or accessories

## Intended Use

- Airsoft training environments
- Controlled, private settings only
- Non-lethal airsoft replicas

## Safety Notes

- Eye protection required at all times
- Never use in public spaces
- Follow local airsoft laws and field rules
- Platform is a **mounting system**, not a weapon

## ROS 2 monitoring workspace


The independent ROS 2 launch runs camera capture, preview and diagnostics.
It never starts main.py, tracking, PID control or CAN transmission. The original
application and PlatformIO firmware remain separate.

### Packages in ros2_ws/src

| Package | Executable | Responsibility |
| --- | --- | --- |
| ward_camera | camera_node | OpenCV and optional Jetson capture |
| ward_perception | perception_node | YOLO detection and annotated images |
| ward_visualisation | visualisation_node | Preview selection and optional display |
| ward_diagnostics | diagnostics_node | Camera and telemetry freshness |
| ward_interfaces | — | AxisStatus and SystemStatus message definitions |
| ward_hardware | hardware_node | Receive MCU telemetry over SocketCAN |
| ward_description | — | STEP assembly meshes, URDF models and RViz configuration |
| ward_simulation | simulation_node | Synthetic joint states and telemetry |
| ward_bringup | — | Launch and YAML configuration |

Each node package can be built separately. For example, from ros2_ws with
ROS sourced, run `colcon build --packages-select ward_camera --symlink-install`,
then `source install/setup.bash` and `ros2 run ward_camera camera_node`.
Use `colcon build --packages-up-to ward_bringup --symlink-install` for the
complete launch stack.

### Build and launch

Run from the repository root with ROS 2 Jazzy installed. For Humble, change the
setup path. Only Jazzy has been tested. Use an initialised rosdep installation.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select ward_hardware --event-handlers console_direct+
ros2 launch ward_bringup ward.launch.py source:=0
```

Use an absolute video path or RTSP URL instead of 0 for file or network input.
For bag playback use camera:=false and play a bag containing /camera/image_raw
in another sourced terminal. Open /monitor/preview in RViz2 with an Image
display. Check /diagnostics with `ros2 topic echo /diagnostics`.

Edit src/ward_bringup/config/params.yaml before launch or pass config:=/absolute/path.yaml.
Set display to true for a desktop OpenCV window. Set jetson_decoder to true
only for H.264 RTSP with Jetson GStreamer plugins and GStreamer-enabled OpenCV.
File playback uses the configured fps. Restart capture after EOF or stream loss.

### Choosing a launch mode

Run these commands after sourcing ROS and the workspace in each terminal.
Stop a launch with Ctrl+C. None of the launches transmits CAN commands.

**Camera monitoring** runs capture, preview and diagnostics. Camera index 0 is
the default. Add can_interface:=can0 for simultaneous read-only telemetry.
Leave out that argument when running the hardware launch separately to avoid
duplicate receivers. For an external image publisher use camera:=false.

```bash
ros2 launch ward_bringup ward.launch.py
ros2 launch ward_bringup ward.launch.py source:=/absolute/path/video.mp4 can_interface:=can0
```

**Hardware only** runs the receiver and diagnostics without a camera or model.
Use an already configured SocketCAN interface. The default is can0. If the
interface is missing the receiver retries and diagnostics reports stale data.
Use the echo commands in another terminal.

```bash
ros2 launch ward_bringup hardware.launch.py can_interface:=can0
ros2 topic echo /hardware/status
ros2 topic echo /diagnostics
```

SystemStatus contains a ROS receipt timestamp, interface name, power flag,
two AxisStatus records and a Y homing flag. The firmware reports speed-mode
values and modes. Frame 0x602 supplies no measured positions, emergency-stop state or firmware
fault codes. Diagnostics marks those fields unavailable. Receiving fresh
telemetry only indicates communication health.

**CAD preview** loads the fixed assembly from `ros2_ws/docs/Turret Full Assemble.step`.
After building, run this command on a graphical desktop.

```bash
ros2 launch ward_bringup simulation.launch.py rviz:=true
```

The default `model:=cad` publishes the model on /simulation/robot_description.
Without RViz it runs headless. The included RViz config uses base_link as
its fixed frame and remaps transforms to /simulation/tf and /simulation/tf_static.
The meshes are pre-generated, so launching requires no CAD software.
Editing the STEP file alone does not update them.

The nine top-level STEP components are fixed links in
`src/ward_description/urdf/ward.urdf` relative to the workspace.
Each STL retains its assembly coordinates in millimetres. The URDF scales
them to metres, rotates CAD +Y to ROS +Z and centres the base at ground level.
The visual envelope is approximately 779 × 328 × 680 mm (X × Y × Z).
Colours are assigned for contrast. Open Cascade skipped two faces in
pitch_movement during triangulation, so small surface gaps may be present.
This display model has no collision geometry, inertia or movable joints.

Run `colcon test --packages-select ward_description --event-handlers console_direct+`
to check the installed mesh files and scale.

**Interactive CAD inspection** opens a separate slider panel alongside RViz.
Stop any previous simulation launch first so only one model publishes transforms.
Run from a graphical session or an SSH terminal with a working forwarded display.

```bash
ros2 launch ward_bringup simulation.launch.py model:=preview rviz:=true
```

Yaw and tilt rotate the entire assembly about a virtual display pivot.
The STEP export groups the support frame and moving geometry together.
The sliders are for inspection only and do not represent measured angles
or mechanical travel. Reset returns to the CAD pose. Freeze locks the panel
while it continues publishing the same pose. It has no physical stop function.
Inspect the virtual angles in radians with
`ros2 topic echo /simulation/joint_states`. Stop the launch with Ctrl+C.

**Synthetic demo** retains the original two-joint example. Use this mode for
testing simulated telemetry, diagnostics and joint states. Add rviz:=true
to display the example model. It does not animate the CAD model.

```bash
ros2 launch ward_bringup simulation.launch.py model:=demo
ros2 topic echo /simulation/hardware/status
ros2 topic echo /simulation/joint_states
ros2 topic echo /simulation/diagnostics
```

### Optional inputs

* Add can_interface:=can0 for a configured SocketCAN device. The hardware
  node reads firmware frame 0x602. Diagnostics flags data older than one second.
* For offline object detection install Ultralytics with Results.summary support
  and compatible PyTorch in the ROS Python environment. These optional packages
  are outside rosdep. From ros2_ws run
  `ros2 launch ward_bringup ward.launch.py source:=/absolute/path/video.mp4 perception:=true model_path:="$PWD/../models/yolov8n.pt"`.
  CPU is the default. The preview prefers /perception/annotated and falls back
  to raw images after two seconds. /perception/detections contains std_msgs/String
  JSON with frame_id, sec, nanosec and a detections list.
* If cv_bridge reports a NumPy ABI conflict with user-installed packages,
  run `export PYTHONNOUSERSITE=1` before building and launching to use system
  packages. This also hides user-installed Ultralytics.
