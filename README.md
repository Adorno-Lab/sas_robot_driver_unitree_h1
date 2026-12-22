# sas_robot_driver_unitree_h1

![GitHub License](https://img.shields.io/github/license/Adorno-Lab/sas_robot_driver_unitree_h1) ![Static Badge](https://img.shields.io/badge/ROS_2-Jazzy-blue) ![Static Badge](https://img.shields.io/badge/powered_by-DQ_Robotics-red) ![Static Badge](https://img.shields.io/badge/SmartArmStack-green) ![Static Badge](https://img.shields.io/badge/Ubuntu-24.04_LTS-orange)

This repository contains a Smart Arm Stack (SAS) driver for the Unitree H1. It builds on the [Unitree B1](https://github.com/Adorno-Lab/sas_robot_driver_unitree_b1/tree/main) and [Unitree G1](https://github.com/Adorno-Lab/sas_robot_driver_unitree_g1/tree/main) drivers, both written by Juan José Quiroz Omaña. Daniel S. J. Derwent maintains the H1 driver. For questions or issues, contact [daniel.derwent@manchester.ac.uk](mailto:daniel.derwent@manchester.ac.uk).

> [!WARNING]
> As described in the [unitree_drivers documentation](https://adorno-lab.github.io/unitree_drivers/), FSM IDs, balance-mode values, and other integer codes used by Unitree SDK 2 are not portable across robot models or firmware versions. The same integer can have different meanings across firmware revisions of one robot. For example, the Unitree G1's "Start" state has been observed at FSM IDs 200, 500, 501, and 801, depending on firmware version and waist DoF configuration.
>
> This driver uses FSM codes defined in `src/DriverUnitreeH1.hpp` that were determined empirically on H1 robots in our lab. They may not be appropriate for your robot. Before using the driver, verify the codes against the `h1_loco_client.hpp` header in your SDK and the firmware installed on the specific H1 you intend to operate.

## Structure of the driver

The driver is organized in layers:

1. **Hardware interface — `DriverUnitreeH1`:** Wraps the Unitree SDK 2 components provided by the [unitree_drivers package](https://github.com/Adorno-Lab/unitree_drivers/tree/main). It handles the hardware-facing operations and exposes the H1's state and commands through a C++ API. The standalone examples use this layer directly.
2. **SAS layer — `sas::RobotDriverUnitreeH1`:** Provides a robot-agnostic `sas::LeggedRobotDriver` interface that sits above the raw hardware interface. It describes the H1 as a floating base with five limbs: `waist`, `left_arm`, `right_arm`, `left_leg`, and `right_leg`.
3. **ROS 2 driver — `sas::LeggedRobotDriverROS`:** Runs the `RobotDriverUnitreeH1` control loop, manages the driver lifecycle, applies mode-dependent command handling, and exposes the base and limbs through the standard SAS ROS 2 topics. The driver node uses the Unitree-facing layer for hardware communication; applications communicate with the driver through ROS 2 or the SAS Legged Robot Driver Client.

For ROS 2 and SAS-client applications, commands pass from the application through the interface to the control loop and then to the H1 hardware layer. Sensor and status data travel back through the same layers to the application. Standalone applications call the hardware-facing C++ API directly.

The package supports three ways to interface with the driver:

- **Standalone C++:** Call `DriverUnitreeH1` directly. This does not require ROS 2, but the application must manage the driver's lifecycle and hardware interface.
- **ROS 2 topics:** Run the ROS 2 driver node and publish commands to, and subscribe to state from, its topics. This gives applications direct control over ROS 2 communication. The H1 ROS 2 driver must already be running on the onboard computer for this interface to connect to it.
- **SAS client:** Use `sas::LeggedRobotDriverClient` for base commands and state, along with a standard `sas::RobotDriverClient` for each limb. The client presents a C++ API over the standard SAS interface, so application code does not need to create and manage the driver's topics directly. The client still uses ROS 2 internally: its node must be spun, and the H1 ROS 2 driver must already be running.

**We recommend the SAS client for most new applications.** It provides a consistent, robot-agnostic interface shared by other Adorno Lab legged-robot drivers. This allows users to develop applications that can be easily applied to any other supported robot. 

The SAS driver framework also supports a configurable watchdog: a watchdog client can send periodic triggers, and the driver can be configured to stop the robot if those triggers stop arriving, such as when the connection to a control computer is lost. Configure and verify the watchdog for your system before relying on it as a safety measure.

In the current H1 implementation, the ROS 2 and SAS interfaces support base velocity and height commands in `WALKING` mode, as well as upper-body joint-position targets (arms and waist). Individual leg joints cannot be commanded directly; the legs are controlled by the robot's locomotion system. Upper-body velocity and torque commands are not currently implemented. All interfaces expose joint positions, velocities, torques, and IMU readings.

The driver can publish the onboard camera feed directly from Unitree's videohub service. With `enable_camera` set to `true` (the real-hardware default), the H1 camera is published through `image_transport` on `/sas_h1/<robot_name>/get/camera/image_raw`. The default output is downscaled to 960x540 and rotated upright; subscribers can select the raw, JPEG-compressed, or H.264 transport. For example, run `ros2 run rqt_image_view rqt_image_view` and select the camera topic and transport. Install `compressed_image_transport` and `ffmpeg_image_transport` to make the JPEG and H.264 transports available. Set `enable_camera:=false` to disable camera polling and publishing. Camera capture is disabled in dummy mode.

Launch files are provided for real hardware (`launch/real_H1_launch.py`) and for development/testing in dummy mode (`launch/dummy_H1_launch.py`). Dummy mode simulates selected data and disables some hardware-connection checks. Do not use it on a real robot or in any setup where its commands could reach real hardware.

## Documentation

[Click here](https://adorno-lab.github.io/sas_robot_driver_unitree_h1/) to access the online documentation. To build the API documentation locally with Doxygen, clone the repository:

```shell
git clone https://github.com/Adorno-Lab/sas_robot_driver_unitree_h1.git
```

Install Doxygen and Graphviz:

```shell
sudo apt install doxygen graphviz
```

Doxygen versions older than 1.11.0 will render the `> [!NOTE]` and `> [!WARNING]` alert syntax used in this README incorrectly. To enjoy them in their full glory, 1.11.0 or newer will be required (or view them online).

From the repository root, build the documentation:

```shell
cd sas_robot_driver_unitree_h1
doxygen Doxyfile
```

The documentation is generated in `build/docs`. Open `build/docs/index.html` in a browser to view it.

## Dependencies

It is recommended to use Docker to build and run the drivers (see installation instructions below). In this case, the only dependencies the host system needs to possess are Docker and git. Nonetheless, the _full_ list of dependencies is given below for users that prefer to run this software in their own environments.

The user Dockerfile pins each source checkout to a commit and detaches it from its remote, so image builds do not depend on a moving branch head. Update `H1_DRIVER_COMMIT` in that Dockerfile when adopting a new driver revision, or override it when building with `H1_DRIVER_COMMIT=<commit> sh h1_driver_build.sh user`. For builds outside Docker, make these dependencies available in the ROS and CMake environment before building this package.

| Dependency | Purpose and notes |
|---|---|
| CMake, Colcon, and a C++ toolchain | Building the CMake/ROS packages. |
| Eigen3 | Linear algebra, see [Eigen docs](https://eigen.tuxfamily.org/). |
| DQ Robotics | Dual-quaternion algebra, see [DQ Robotics docs](https://dqrobotics.github.io/). |
| ROS 2 Jazzy and `ament_cmake` | ROS build and runtime environment, see [ROS 2 Jazzy docs](https://docs.ros.org/en/jazzy/). |
| ROS packages: `rclcpp`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `image_transport` | ROS APIs and message types. |
| OpenCV (`libopencv-dev`) | Camera image decoding and processing ([OpenCV documentation](https://docs.opencv.org/4.x/)); used to supply robot camera feed. |
| SAS packages: `sas_core`, `sas_common`, `sas_robot_driver`, and `sas_conversions` | Smart Arm Stack (SAS) interfaces and utilities, see  [SAS Website](https://smartarmstack.github.io/). |
| `sas_tools` and `sas_legged_msgs` | Legged-driver API and message definitions, cloned into the ros2 workspace from [Adorno-Lab/sas_tools](https://github.com/Adorno-Lab/sas_tools). Tested at commit [`f376f7d`](https://github.com/Adorno-Lab/sas_tools/tree/f376f7dba8b9c3801eb4207bfa8559745ecc8f0d). |
| `unitree_drivers` | "Lego Block" classes shared between several Adorno Lab robot drivers that centralise code for interfacing with Unitree robots, cloned from [Adorno-Lab/unitree_drivers](https://github.com/Adorno-Lab/unitree_drivers), then built and installed with CMake. Tested at commit [`6f146af`](https://github.com/Adorno-Lab/unitree_drivers/tree/6f146afadae769e71a597b18fe21f2918b67ad9c). |
| `unitree_sdk2` | Unitree robot SDK, cloned from [unitreerobotics/unitree_sdk2](https://github.com/unitreerobotics/unitree_sdk2), then built and installed with CMake. Tested at commit [`21d0a3b`](https://github.com/unitreerobotics/unitree_sdk2/tree/21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b). |

## Installation

These installation instructions will assume that Docker is used to install the containers.

A [user Dockerfile](docker/Dockerfile.user) is provided, which uses a frozen base image containing the latest stable build of this package and all necessary dependencies. All code within the container is frozen, meaning that future updates to dependencies will not be automatically reflected inside the container. This provides protection against future updates breaking the driver.

A [development Dockerfile](docker/Dockerfile.dev) is also available, which copies the local checkout of this repository into the image rather than cloning the most recent stable release. This image may be subject to regular changes as part of ongoing development, and is not guaranteed to be suitable for external use. The remainder of this guide will presume use of the user Dockerfile.

To install the driver, begin by ensuring that Docker is installed on the host computer and on the robot's onboard development computer. 

This documentation presumes that the robot does not have internet access, meaning that the container image must be built on the host machine and transferred to the robot.

Clone this repository:

```shell
git clone https://github.com/Adorno-Lab/sas_robot_driver_unitree_h1.git
```

Build the recommended user image using the provided helper script:

```shell
cd sas_robot_driver_unitree_h1
sh h1_driver_build.sh
```

The default build creates `sas_robot_driver_unitree_h1:latest` from `docker/Dockerfile.user`. To build the development image instead, run `sh h1_driver_build.sh dev`; it creates `sas_robot_driver_unitree_h1:dev` from `docker/Dockerfile.dev`. The development image is intended for maintainers and is not the recommended image for external users.

> [!NOTE]
> The H1 uses an x86_64 architecture, and `h1_driver_build.sh` assumes that the host computer is also x86_64. If it is not, build the image using emulation.

Save the image to a tar archive so that it can be transferred to the robot:

```shell
docker save -o h1_drivers.tar sas_robot_driver_unitree_h1:latest
```

Once the image is ready, power on the robot by following [Unitree's H1 quick-start instructions](https://support.unitree.com/home/en/H1_developer/quick_start). Connect the robot to the host computer using Ethernet or a local wireless network, then transfer the image to the robot:

```shell
scp h1_drivers.tar unitree@<YOUR-ROBOTS-IP-ADDRESS>:~
```

Connect to the robot over SSH:

```shell
ssh -X unitree@<YOUR-ROBOTS-IP-ADDRESS>
```

Then load the image:

```shell
docker load -i h1_drivers.tar
```

## Running the drivers

> [!WARNING]
> Starting the driver will cause the robot to move, including taking steps to maintain its balance. Before launching it, put the H1 in [preparation mode / ready state](https://support.unitree.com/home/en/H1_developer/quick_start), ensure its feet are on the floor and its weight is supported by a lifting device, and move everyone to a safe distance.

Launch the driver with:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 <YOUR_ROBOT_NAME>
```

The inclusion of `-e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \` in the above command is optional. Replace `<YOUR_ROS_DOMAIN_ID>` with your ROS domain ID to ensure that the driver uses the same domain as any other applications it needs to communicate with (_e.g._, controllers).; If omitted, the container uses the default value of `42`. 

By contrast, the parameter `<YOUR_ROBOT_NAME>` is required, and identifies the robot in its ROS 2 node and topic names. By giving each robot a unique name, users may run multiple independent H1 drivers in the same ROS domain while keeping their ROS2 topics separate. Do not use `dummy` or `bash` as the robot name; these values are reserved for development modes described below.

Stop the driver by pressing `Ctrl+C` in the terminal.

To run the driver with Docker Compose, add a service such as:

```yaml
services:
  h1_driver:
    image: sas_robot_driver_unitree_h1:latest
    command: ["<YOUR_ROBOT_NAME>"]

    environment:
      ROS_DOMAIN_ID: "<YOUR_ROS_DOMAIN_ID>"
      
    privileged: true
    network_mode: host
    ipc: host
    stdin_open: true
    tty: true
    restart: "no"
```

## Developer tools

The development image uses the local checkout of this repository, rather then the lates stable release. It can be built with `sh h1_driver_build.sh dev`.

To open an interactive Bash session without starting the driver automatically, run:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1:dev bash
```

To reflect local changes in the container immediately, use the helper script `sh h1_driver_bind_mount_start.sh`. This script starts an interactive session in the development container and bind-mounts the repository over the H1 package in `/root/ros_ws/src`. The workspace's `install/` overlay remains available. Inside the container, run `build_and_source` to rebuild the H1 package and its dependencies, then source the updated workspace:

```shell
build_and_source
```

This package also supports a "dummy mode", which allows developers to test the driver on a computer that is not connected to a real H1. It simulates selected readings, such as IMU data, and is intended for development only. Never use dummy mode on a real robot or on the H1's onboard computer, as some safety features may be disabled (e.g., checks that the hardware remains connected).

To run the driver in dummy mode, use:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1:dev dummy
```

## Examples

Examples are provided for all three interfaces: standalone C++ (`examples/standalone_examples/`), ROS 2 topics (`examples/ROS2_examples/`), and the SAS client (`examples/client_examples/`). Each set contains a movement example and a telemetry printer:

- Printer examples report joint positions, velocities, and torques, as well as IMU data.
- Movement examples raise and lower the base, move the arms, and walk forward and backward.

To run the examples, first build the package on the H1 as described above. To run the ROS2 or SAS Client examples from another computer, build a local copy of the package on that computer as well.

### Standalone Examples

The standalone examples in `examples/standalone_examples/` demonstrate the hardware-facing C++ API and can be used for a basic operational check after changes. They call `DriverUnitreeH1` directly, without the ROS 2 interface or SAS client layer, and each example manages its own driver instance.

To run a standalone example, SSH into the robot and ensure that no other driver or example is running. Then open an interactive container session:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 bash
```

> [!WARNING]
> Running either of the examples will cause the robot to start moving!

Run either executable:

```shell
build/sas_robot_driver_unitree_h1/standalone_movement_example
```

or:

```shell
build/sas_robot_driver_unitree_h1/standalone_printer_example
```

Pass the optional `--dummy` argument to run an example with the dummy driver instead of connecting to a real robot. For example:

```shell
build/sas_robot_driver_unitree_h1/standalone_movement_example --dummy
```

The source files are `examples/standalone_examples/movement_example_standalone.cpp` and `examples/standalone_examples/printer_example_standalone.cpp`.

### ROS 2 Examples

The ROS 2 examples demonstrate how to communicate with a running driver through ROS 2 topics. The driver must already be running on the H1's onboard computer. The movement example requests `WALKING` mode and waits for the driver to accept commands before sending motion targets. On completion, it requests `IDLE`. Neither of the ROS2 examples manage the driver's connection or lifecycle.

Use two terminals. In the first terminal (the _driver terminal_), SSH into the robot and launch the driver:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 example
```

The command assigns the robot the name `example`, which is the default name used by the examples. If a different name is used, then users must pass the `robot_prefix` parameter to the example script at runtime as shown below.

Run the example from a second terminal (the _control terminal_). This terminal can be on the H1's onboard computer or on another computer connected to the same network. A remote control computer must have a local build of this package so that it can run the example executable from inside the Docker container. Whether the control terminal uses the onboard computer or a remote computer, the process is the same.

Start an interactive session for the control terminal:

```shell
docker run \
    -it \
    --name unitree_h1_control_terminal \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 bash
```

If both terminals run on the onboard computer, the driver and control containers must have different Docker names. The above command therefore assigns the name `unitree_h1_control_terminal` to the interactive session container.

Check that the driver is discoverable from the control terminal:

```shell
ros2 topic list
```

The command should list topics published by the H1 driver. If the driver topics are not present, resolve the ROS 2 network or domain configuration before continuing.

> [!WARNING]
> Running either of the examples will cause the robot to start moving!

Run either example from the control terminal:

```shell
build/sas_robot_driver_unitree_h1/ROS2_movement_example
```

or

```shell
build/sas_robot_driver_unitree_h1/ROS2_printer_example
```

Both examples use `/sas_h1/example` as the default topic prefix. Override it when the driver uses a different name or namespace:

```shell
build/sas_robot_driver_unitree_h1/ROS2_movement_example --ros-args -p robot_prefix:=/sas_h1/my_robot
```

The source files are `examples/ROS2_examples/movement_example_ros2.cpp` and `examples/ROS2_examples/printer_example_ros2.cpp`.

### SAS Client Examples

The SAS client examples perform the same movement and telemetry tasks through the client API. The client handles the standard topic subscriptions and publishers, so application code does not need to wire them up directly. As with other ROS 2 applications, the client node must be spun to receive state updates.

The movement example uses `LeggedRobotDriverClient` for the high-level mode, base height, and twist, and a `RobotDriverClient` for each upper-body limb. The printer uses client getters to read limb joint states and IMU data.

As with the ROS 2 topic examples, the SAS client examples require the driver to be running on the H1's onboard computer. In the _driver terminal_, SSH into the robot and launch the driver:

```shell
docker run \
    -it \
    --name sas_robot_driver_unitree_h1 \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 example
```

In the _control terminal_ — on either the onboard computer or another computer on the same network — start an interactive session:

```shell
docker run \
    -it \
    --name unitree_h1_control_terminal \
    --rm \
    --privileged \
    --network host \
    --ipc host \
    --stop-timeout 40 \
    -e ROS_DOMAIN_ID=<YOUR_ROS_DOMAIN_ID> \
    sas_robot_driver_unitree_h1 bash
```

> [!WARNING]
> Running either of the examples will cause the robot to start moving!

Run either example in the control terminal:

```shell
build/sas_robot_driver_unitree_h1/client_movement_example
```

or

```shell
build/sas_robot_driver_unitree_h1/client_printer_example
```

These examples also use `/sas_h1/example` as the default topic prefix. Override it if needed:

```shell
build/sas_robot_driver_unitree_h1/client_movement_example --ros-args -p robot_prefix:=/sas_h1/my_robot
```

The source files are `examples/client_examples/movement_example_client.cpp` and `examples/client_examples/printer_example_client.cpp`.

### Accessing the camera feed

The robot's onboard camera feed is available whenever the robot driver is running, as long as it isn't in dummy mode. The camera feed can be accessed by opening another terminal using the same ROS domain ID as the driver, entering

```shell
ros2 run rqt_image_view rqt_image_view
```

and selecting the camera topic.