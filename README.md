# pxIsaacSimURDFImporter

***pxIsaacSimURDFImporter*** builds on top of [Isaac Sim's URDF Importer](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/importer_exporter/ext_isaacsim_asset_importer_urdf.html) and extends its functionality. It is a **ROS 2 package** for simulating robots in NVIDIA Omniverse Isaac Sim, handling URDF/xacro to USD conversion, sensor integration (cameras, LiDARs), joint drive configuration, and ROS 2 bridge publishing.

We believe that a single source of truth for robot models simplifies development and integration. By **maintaining only one model**—defined in URDF—we ensure consistency across platforms. This URDF serves as the common origin for both ROS 2 and Isaac Sim, enabling a streamlined workflow between simulation and real-world deployment.

For more details, check out our **ROSCon DE 2024 presentation** [*ROS2 Workflows in Omniverse Isaac Sim: Digital Twins & ros2_control*](https://roscon2024.de/presentations/S3_P3__ROS2_Workflows_in_Omniverse_Isaac_Sim_Digital_Twins_ros2_control.pdf). Also see our **CASE 2025 paper** [*Simulation-to-Reality Hyperparameter Optimization of MPPI Controllers via Bayesian Optimization in NVIDIA Omniverse Isaac Sim*](https://proximityrobotics.github.io/OmniMPPI/).

## Table of Contents
- [First Setup](#first-setup)
- [Quick Start](#quick-start)
- [Build](#build)
- [Configuration](#configuration)
  - [Full Configuration Template](#full-configuration-template)
  - [Path Resolution](#path-resolution)
  - [Key Components](#key-components)
- [Custom URDF Extensions](#custom-urdf-extensions)
  - [Joint Drive Properties](#joint-drive-properties)
  - [Camera](#camera)
    - [Camera Configuration](#camera-configuration)
  - [LiDAR](#lidar)
    - [LiDAR Configuration](#lidar-configuration)
  - [Contact Sensor](#contact-sensor)
- [Simulation Robot Interface](#simulation-robot-interface)

## First Setup

1. From the Omniverse Container Installation Documentation make sure that all the requirements under [***Container Setup***](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_container.html#container-setup) are met.
2. Download the ***Isaac Sim WebRTC Streaming Client*** from the [*Latest Release*](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html#latest-release) section.
3. **Clone** [***pxIsaacSimDocker***](https://github.com/ProximityRobotics/px_isaacsim_docker) and follow the steps in its README:
    ```bash
    # Clone pxIsaacSimDocker repo
    git clone https://github.com/ProximityRobotics/px_isaacsim_docker.git

    # Add pxIsaacSimURDFImporter repo
    vcs import < dependencies.repos

    # Build the docker image
    ./docker/build_image.sh
    ```
    You will now have the pxIsaacSimURDFImporter repo in *px_isaacsim_docker/ros2_ws/src/px_isaacsim_urdf_importer*.

    If you have your **own docker setup**, you can clone pxIsaacSimURDFImporter directly into your workspace as a ROS 2 package instead.
4. Now, you are set up to use Isaac Sim and the functionalities of this repository as described in [***Quick Start***](#quick-start).


## Quick Start

1. Make sure all steps in [***First Setup***](#first-setup) have been completed.
2. Run the docker container:
    ```bash
    ./docker/run_container.sh

    # If you make changes in your ROS 2 packages after the docker image has been built, rebuild the workspace:
    cd ~/ros2_ws
    colcon build
    source install/local_setup.bash
    ```
3. Start Isaac Sim:
    ```bash
    ros2 launch px_isaacsim_urdf_importer simulation.launch.py
    ```
    This will start the simulation with a scene containing a ground plane and a light source. No robots will be present by default. To add robots, [configure](#configuration) the simulation.

## Build

```bash
cd /home/robot/ros2_ws
colcon build --packages-select px_isaacsim_urdf_importer
source install/local_setup.bash
```

## Configuration

The launch file accepts a `config_file` argument pointing to a YAML file (default: `config/config.yaml`).

### Full Configuration Template

```yaml
app:
  viewport_resolution: [1920, 1080]   # optional; default: [1280, 720]
  window_resolution: [2560, 1440]     # optional; default: [1920, 1080]
  renderer: "PathTracing"             # optional; default: "RaytracedLighting"

run_script:                           # optional; default: px_isaacsim_urdf_importer's run_simulation.py
  package_or_path: my_ros_package
  relative_file: scripts/run_simulation.py

scene:                                # optional; default: scene with only ground plane + light
  package_or_path: https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1
  relative_file: path/to/scene.usd

sim_robot_interface:                  # optional; global default; can be overridden per robot
  class_path: px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface

robots:
  - package_or_path: /path/to/robot
    relative_file: robot.urdf.xacro
    xacro_mappings: {"use_sim": "True"}
    sim_robot_interface: my_pkg.sim_robot_interface.SimRobotInterface  # optional per-robot override
    namespace: "robot1"
    position: [0.0, 0.0, 0.0]
    orientation: [1.0, 0.0, 0.0, 0.0]  # wxyz quaternion
    publish_odometry: true
    draw_pointcloud: ["lidar_sensor_name"]  # enable pointcloud visualization for a specific sensor

  - package_or_path: second_robot_pkg
    relative_file: urdf/second_robot.urdf.xacro
    position: [3.0, -2.0, 0.0]
    import_config_parameters: {"fix_base": True}  # set parameters for the import config (isaacsim.asset.importer.urdf._urdf.ImportConfig)
    # namespace not defined --> no namespace

  - package_or_path: /path/to/robot/usd
    relative_file: robot.usd
    namespace: null  # automatically use robot name from URDF file as namespace
```

### Path Resolution

`package_or_path` can be:
- A **ROS 2 package name** — resolved via `ament_index_python`
- An **absolute filesystem path**
- An **HTTP/HTTPS URL** — for Omniverse cloud assets

## Execution Flow

```
simulation.launch.py
  └─ run_simulation.py
       └─ Simulation (simulation.py)
            └─ PxIsaacSimUrdfImporter (urdf_importer.py)
                 ├─ sensors/camera.py
                 ├─ sensors/lidar.py
                 └─ sensors/ros.py
```

### Key Components

| File | Purpose |
|------|---------|
| `launch/simulation.launch.py` | Entry point; loads config, resolves paths, spawns simulation |
| `scripts/run_simulation.py` | CLI arg parsing, ROS 2 init, main simulation loop |
| `scripts/simulation.py` | Isaac Sim `SimulationApp` wrapper; world/physics setup |
| `scripts/urdf_importer.py` | URDF→USD conversion, joint properties, sensor import |
| `scripts/sensors/camera.py` | Camera prim creation, distortion model config |
| `scripts/sensors/lidar.py` | RTX LiDAR prim creation from JSON/YAML config |
| `scripts/sensors/ros.py` | ROS 2 publisher attachment (Image, CameraInfo, PointCloud2, LaserScan) |
| `px_isaacsim_urdf_importer/sim_robot_interface.py` | Base ROS 2 Node; joint state pub/sub, optional odometry |
| `px_isaacsim_urdf_importer/simulation_time_publisher.py` | Publishes sim time to `/clock` |
| `px_isaacsim_urdf_importer/static_tf_broadcaster.py` | Publishes a fixed TF transform; world -> odom automatically if `use_odometry` |

## Custom URDF Extensions

### Joint Drive Properties

Configure Isaac Sim joint drives directly in URDF via the `<isaac_drive_api>` tag:

```xml
<joint name="wheel_joint">
  <isaac_drive_api
    target_type="velocity"
    stiffness="0.0"
    damping="1000.0"
    max_force="500.0"
    max_velocity="10.0"
  />
</joint>
```

Supported attributes: `target_type` (`position`|`velocity`|`force`|`acceleration`), `drive_type` (`force`|`acceleration`), `stiffness`, `damping`, `natural_frequency`, `damping_ratio`, `friction`, `strength`, `max_force`, `max_velocity`.

### Camera

Declare [cameras](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_camera.html) in URDF with a `<isaacsim_sensor type="camera">` tag. Each `<stream>` maps to a camera prim and a set of ROS 2 topics. Two streams can share the same camera prim, e.g. a depth and a color stream with the same properties, or have their own separate prims.

```xml
<!-- Minimal viewport camera (no ROS topics) -->
<isaacsim_sensor name="viewport_camera" type="camera">
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0 0 1.5" />
</isaacsim_sensor>

<!-- Camera with USD asset and ROS topics -->
<isaacsim_sensor name="realsense" type="camera">
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0.1 0 0.5" />
  <usd file="https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Sensors/Intel/RealSense/rsd455.usd" />
  <stream type="color" relative_prim_path="RSD455/Camera_OmniVision_OV9782_Color">
    <topic name="realsense/color/camera_info" msg_type="CameraInfo" />
    <topic name="realsense/color/image" msg_type="Image" />
  </stream>
  <stream type="depth" relative_prim_path="RSD455/Camera_Pseudo_Depth">
    <topic name="realsense/depth/image" msg_type="Image" />
    <topic name="realsense/depth/points" msg_type="PointCloud2" />
  </stream>
</isaacsim_sensor>

<!-- Camera with per-stream JSON config -->
<isaacsim_sensor name="my_cam" type="camera">
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0.1 0 0.5" />
  <stream type="color" relative_prim_path="color_sensor">
    <config file="package://my_robot_description/config/my_cam_color_config.json" />
    <topic name="my_cam/color/camera_info" msg_type="CameraInfo" />
    <topic name="my_cam/color/image" msg_type="Image" />
  </stream>
  <stream type="depth" relative_prim_path="depth_sensor">
    <config file="package://my_robot_description/config/my_cam_depth_config.json" />
    <topic name="my_cam/depth/image" msg_type="Image" />
    <topic name="my_cam/depth/points" msg_type="PointCloud2" />
  </stream>
</isaacsim_sensor>

<!-- Camera with a single shared JSON config -->
<isaacsim_sensor name="configured_camera" type="camera">
  <parent link="base_link" />
  <origin rpy="0 0 0.4" />
  <config file="package://my_robot_description/config/camera_config.json" />
  <stream type="color">
    <topic name="camera/color/camera_info" msg_type="CameraInfo" />
    <topic name="camera/color/image" msg_type="Image"/>
  </stream>
  <stream type="depth">
    <topic name="camera/color/camera_info" msg_type="CameraInfo" />
    <topic name="camera/color/image" msg_type="Image"/>
  </stream>
</isaacsim_sensor>
```

#### Camera Configuration

The camera prim can be defined by using a USD file or a JSON configuration file. A JSON configuration file holds parameters for the `isaccsim.sensors.camera.Camera` class.

**Available camera parameters** are described in the Isaac Sim docs for [`isaacsim.sensors.camera.Camera`](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.sensors.camera/docs/index.html#isaacsim.sensors.camera.Camera).

**Additionally, the following parameters** can be set in the JSON config. Their descriptions can be found in their respective setter function in the Isaac Sim docs as well.
| Parameter | Type | Setter Function|
|-----------|------|----------------|
| `focal_length` | float | `set_focal_length` |
| `focus_distance` | float | `set_focus_distance` |
| `f_stop` | float | `set_lens_aperture` |
| `projection_mode` | str | `set_projection_mode` |
| `stereo_role` | str | `set_stereo_role` |
| `horizontal_aperture` | float | `set_horizontal_aperture` |
| `vertical_aperture` | float | `set_vertical_aperture` |
| `shutter_properties` [`delay_open`, `delay_close`] | list[float] | `set_shutter_properties` |

The camera's **distortion model** is described with a `distortion_model` parameter in the JSON config. This parameter needs a `name` and the distortion model-specific properties. The required properties per name can be found in the Isaac Sim docs with the following setter functions:
| Distortion Model Name | Setter Function |
|-----------------------|-----------------|
| `"pinhole"` | Removes any distortion -> no properties required | 
| `"ftheta"` | `set_ftheta_properties` | 
| `"kannala_brandt_k3"` | `set_kannala_brandt_k3_properties` | 
| `"rad_tan_thin_prism"` | `set_rad_tan_thin_prism_properties` | 
| `"lut"` | `set_lut_properties` | 
| `"opencv_pinhole"` | `opencv_pinhole` | 
| `"opencv_fisheye"` | `opencv_fisheye` | 

> Note: Only distortion models `opencv_pinhole` and `opencv_fisheye` are fully supported for ROS 2 bridge publishing.

### LiDAR

Declare [LiDAR sensors](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_rtx_lidar.html) in URDF with `<isaacsim_sensor type="lidar">`. Use a `<config>` element pointing to a JSON or YAML file to define the sensor parameters, or a `<usd>` element to load a pre-built USD asset. If the default Prim in the USD file is an OmniLidar instead of an Xform Prim, you need to define that as well.

```xml
<!-- LiDAR from a JSON/YAML config -->
<isaacsim_sensor name="lidar" type="lidar" >
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0 0 0.3" />
  <config file="package://my_robot_description/config/lidar_config.json" />
  <stream type="pointcloud">
    <topic name="lidar/points" msg_type="PointCloud2" />
  </stream>
</isaacsim_sensor>

<!-- LiDAR from a USD asset with OmniLidar as default Prim-->
<isaacsim_sensor name="my_lidar" type="lidar" >
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0 0 0.3" />
  <usd file="package://my_robot_description/usd/my_lidar.usd" type="OmniLidar"/>
  <stream type="laserscan">
    <topic name="lidar/scan" msg_type="LaserScan" />
  </stream>
</isaacsim_sensor>

<!-- LiDAR from a USD asset with Xform as default Prim and OmniLidar at /XformPrim/OmniLidarPrim-->
<isaacsim_sensor name="my_lidar" type="lidar" >
  <parent link="base_link" />
  <origin rpy="0 0 0" xyz="0 0 0.3" />
  <usd file="package://my_robot_description/usd/my_second_lidar.usd" />
  <stream type="laserscan" relative_prim_path="OmniLidarPrim">
    <topic name="lidar/scan" msg_type="LaserScan" />
  </stream>
</isaacsim_sensor>
```

#### LiDAR Configuration

Configs can be **full configs** (with `emitterStates` arrays) or **base configs** that generate emitter arrays automatically.

Example of a **base config** (emitter arrays generated at runtime):

```json
{
    "marketName": "My LiDAR",
    "modelName": "My LiDAR N1",
    "modelVendor": "Vendor",
    "modelVersion": "1.0.0",
    "scanType": "SOLID_STATE",
    "numLines": 6,
    "numRaysPerLine": [8, 8, 8, 8, 8, 8],
    "azimuthMin": -70,
    "azimuthMax": 70,
    "elevationMin": -30,
    "elevationMax": 30,
    "fps": 10,
    "verticalZones": 3,
    "horizontalZones": 2,
    "relativeOutput": "generated/my_lidar_config.json",
    "nearRangeM": 0.1,
    "farRangeM": 50.0,
    "numberOfChannels": 48,
    "numberOfEmitters": 48,
    "emitterStateCount": 1,
    "maxReturns": 1,
    "reportRateBaseHz": 10,
    "scanRateBaseHz": 10
}
```

When `relativeOutput` is set, the generated full config is written to that path (relative to the config file) on first run.

Required fields: `numLines`, `numRaysPerLine`, `scanType` (`SOLID_STATE` or `ROTARY`).

More info on the available LiDAR parameters can be found in the online docs for [**Omni Sensors Schema**](https://docs.omniverse.nvidia.com/kit/docs/omni.usd.schema.omni_sensors/107.3.1/omni_sensors_schema.html). Specifically sections *OmniSensorGenericLidarCoreEmitterStateAPI* and *OmniSensorGenericLidarCoreAPI* might be helpful.

### Contact Sensor

Declare [contact sensors](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/sensors/isaacsim_sensors_physics_contact.html) in URDF with a `<isaacsim_sensor type="contact">` tag. Each `<stream>` maps to a contact sensor prim and a ROS 2 topic. You can set the contact sensor parameter directly with the `<parameter>` element. Contact Sensor prims in Isaac Sim output a single force value independent from direction. For simplicity the [`ContactSensorPublisher`](./px_isaacsim_urdf_importer/contact_sensor_publisher.py) publishes the force value always as `message.wrench.force.z` in the `WrenchStamped` message. In the importer this type of sensor is meant to be used to simulate strain gauge sensors.

```xml
<isaacsim_sensor name="contact_sensor" type="contact">
    <parent link="contact_sensor_frame" />
    <parameter frequency="60" threshold_min="0" threshold_max="10000000" />
    <stream type="force">
        <topic name="contact_sensor/wrench" msg_type="WrenchStamped" />
    </stream>
</isaacsim_sensor>
```

## Simulation Robot Interface

`SimRobotInterface` is a ROS 2 node that bridges the Isaac Sim robot with ROS 2. It publishes joint states and subscribes to joint commands, and optionally publishes odometry. The default implementation works out of the box for most robots.

To implement custom robot control, you can write your own class and point to it in the main config (see [*Configuration*](#configuration)):

```yaml
sim_robot_interface:
  class_path: my_pkg.sim_robot_interface.MySimRobotInterface
```
