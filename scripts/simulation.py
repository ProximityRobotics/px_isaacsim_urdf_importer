#
#  Copyright 2026 Proximity Robotics & Automation GmbH
#
#  Licensed under the Apache License, Version 2.0 (the “License”);
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an “AS IS” BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#


"""High-level Isaac Sim simulation wrapper.

Extends :class:`isaacsim.SimulationApp` with scene management, robot import
helpers and ROS 2 robot-interface setup.
"""

from __future__ import annotations
import carb
from typing import Any

from isaacsim import SimulationApp

from utils.file_validation import is_usd_filepath_valid
from scripts.utils.import_utils import import_class


class Simulation(SimulationApp):
    """Isaac Sim application with scene, robot-import and ROS 2 interface helpers.

    Extends :class:`~isaacsim.SimulationApp` by enabling required extensions,
    creating a physics :class:`~isaacsim.core.api.World`, and providing
    convenience methods for loading robots and setting up ROS 2 robot-interface
    nodes.
    """

    def __init__(
        self,
        window_resolution: tuple[int, int] | list[int] = (1920, 1080),
        viewport_resolution: tuple[int, int] | list[int] = (1280, 720),
        renderer: str = "RaytracedLighting",
        scene_description: str = None,
    ):
        """Initialize the simulation application and world.

        Starts :class:`~isaacsim.SimulationApp`, enables required Isaac Sim
        extensions, creates the physics world at 360 steps/s, and loads the scene.

        :param window_resolution: Application window size ``(width, height)`` in pixels.
        :type window_resolution: tuple[int, int] | list[int]
        :param viewport_resolution: Viewport render resolution ``(width, height)`` in pixels.
        :type viewport_resolution: tuple[int, int] | list[int]
        :param renderer: Isaac Sim renderer backend (e.g. ``"RaytracedLighting"``, ``"PathTracing"``).
        :type renderer: str
        :param scene_description: Path to a USD scene file, or ``None`` for a default
            scene with a ground plane and a light source.
        :type scene_description: str | None
        """
        super().__init__(
            {
                "renderer": renderer,
                "headless": True,
                "width": viewport_resolution[0],
                "height": viewport_resolution[1],
                "window_width": window_resolution[0],
                "window_height": window_resolution[1],
                "hide_ui": False,
            }
        )

        # Enable extensions
        global isaacsim_utils
        import isaacsim.core.utils as isaacsim_utils

        isaacsim_utils.extensions.enable_extension("omni.kit.livestream.webrtc")
        isaacsim_utils.extensions.enable_extension("isaacsim.ros2.bridge")
        isaacsim_utils.extensions.enable_extension("omni.usdphysics.ui")
        isaacsim_utils.extensions.enable_extension("omni.physx.bundle")
        isaacsim_utils.extensions.enable_extension("isaacsim.util.physics")

        # Import modules after SimulationApp has been initialized and extensions have been enabled
        global PxIsaacSimUrdfImporter, SingleArticulation, Node, PhysxSchema, MultiThreadedExecutor
        global isaacsim_api

        from rclpy.node import Node
        from rclpy.executors import MultiThreadedExecutor

        from pxr import PhysxSchema
        import isaacsim.core.api as isaacsim_api
        from isaacsim.core.prims import SingleArticulation

        from urdf_importer import PxIsaacSimUrdfImporter

        # Initialize urdf_importer
        self.urdf_importer = None

        # Get the current stage
        self.stage = self.context.get_stage()

        # Create world
        self.world = isaacsim_api.World(
            stage_units_in_meters=1.0,
            physics_prim_path="/World/Physics/PhysicsScene",
        )
        self.world.get_physics_context().set_gravity(-9.81)
        # TODO: Make time steps per second configurable
        physxSceneAPI = PhysxSchema.PhysxSceneAPI.Get(
            self.stage, "/World/Physics/PhysicsScene"
        )
        physxSceneAPI.CreateTimeStepsPerSecondAttr(360)

        self.create_scene(scene_description=scene_description)

        isaacsim_api.SimulationContext(stage_units_in_meters=1.0).initialize_physics()

    # TODO: Add function to create a camera or lidar sensor (optionally with ros topics)
    def import_robots(
        self,
        robot_descriptions: list[str],
        xacro_mappings: list[dict[str, str] | None] | None = None,
        robot_positions: list[list[float] | None] | None = None,
        robot_orientations: list[list[float] | None] | None = None,
        import_config_parameters_list: list[dict | None] | None = None,
        namespaces: list[str | None] | None = None,
        draw_pointcloud_sensors: list[list[str]] = None,
        executors: list[MultiThreadedExecutor | None] | None = None,
    ) -> tuple[list[SingleArticulation], list[dict[str, dict[str, str | list[str]]]]]:
        """Import multiple robots into the simulation.

        Calls :meth:`import_robot` for each entry in *robot_descriptions*,
        padding all optional per-robot lists with ``None`` when not provided.

        :param robot_descriptions: Paths to URDF or XACRO files.
        :type robot_descriptions: list[str]
        :param xacro_mappings: Per-robot xacro substitution mappings.
        :type xacro_mappings: list[dict[str, str] | None] | None
        :param robot_positions: Per-robot spawn positions ``[x, y, z]``.
        :type robot_positions: list[list[float] | None] | None
        :param robot_orientations: Per-robot spawn orientations as quaternions ``[w, x, y, z]``.
        :type robot_orientations: list[list[float] | None] | None
        :param namespaces: Per-robot ROS 2 node namespaces.
        :type namespaces: list[str | None] | None
        :param draw_pointcloud_sensors: Per-robot list of sensor names to visualize as point clouds.
        :type draw_pointcloud_sensors: list[list[str]] | None
        :param executors: Per-robot ROS 2 executors for sensor nodes.
        :type executors: list[MultiThreadedExecutor | None] | None
        :returns: Tuple of ``(robots, ros2_control_interfaces_list)``.
        :rtype: tuple[list[SingleArticulation], list[dict[str, dict[str, str | list[str]]]]]
        """
        # Initialize required lists
        robots = []
        ros2_control_interfaces_list = []

        def ensure_list(value, n):
            return [None] * n if value is None else value

        # TODO: Make insure_list calls prettier and import_robot calls
        # parameters = locals()
        # descriptions = parameters.pop("robot_descriptions")
        # parameters.pop("self")

        # for key, value in parameters.items():

        n_description = len(robot_descriptions)
        xacro_mappings = ensure_list(xacro_mappings, n_description)
        robot_positions = ensure_list(robot_positions, n_description)
        robot_orientations = ensure_list(robot_orientations, n_description)
        import_config_parameters_list = ensure_list(import_config_parameters_list, n_description)
        namespaces = ensure_list(namespaces, n_description)
        draw_pointcloud_sensors = ensure_list(draw_pointcloud_sensors, n_description)
        executors = ensure_list(executors, n_description)

        # Import robots
        for idx, robot_description in enumerate(robot_descriptions):
            robot, ros2_control_interface = self.import_robot(
                robot_description,
                xacro_mappings=xacro_mappings[idx],
                position=robot_positions[idx],
                orientation=robot_orientations[idx],
                import_config_parameters=import_config_parameters_list[idx],
                namespace=namespaces[idx],
                draw_pointcloud=draw_pointcloud_sensors[idx],
                executor=executors[idx],
            )
            robots.append(robot)
            ros2_control_interfaces_list.append(ros2_control_interface)

        return robots, ros2_control_interfaces_list

    def import_robot(
        self,
        robot_description: str,
        xacro_mappings: dict[str, str] | None = None,
        position: list[float] | None = None,
        orientation: list[float] | None = None,
        importer: PxIsaacSimUrdfImporter | None = None,
        force_overwrite: bool = True,
        import_config_parameters: dict | None = None,
        namespace: str | None = None,
        draw_pointcloud: list[str] | None = None,
        executor: MultiThreadedExecutor | None = None,
    ) -> tuple[SingleArticulation, dict[str, str | list[str]]]:
        """Import a single robot and add it to the world scene.

        :param robot_description: Path to a URDF or XACRO file.
        :type robot_description: str
        :param xacro_mappings: Xacro substitution key-value pairs.
        :type xacro_mappings: dict[str, str] | None
        :param position: Spawn position ``[x, y, z]``. Defaults to origin.
        :type position: list[float] | None
        :param orientation: Spawn orientation as quaternion ``[w, x, y, z]``. Defaults to identity.
        :type orientation: list[float] | None
        :param importer: Existing :class:`~urdf_importer.PxIsaacSimUrdfImporter` to reuse.
        :type importer: PxIsaacSimUrdfImporter | None
        :param force_overwrite: Overwrite an existing USD file if ``True``. Needs to be ``False``
            if you want to have multiple instances of the same robot. Defaults to ``True``.
        :type force_overwrite: bool
        :param namespace: ROS 2 node namespace.
        :type namespace: str | None
        :param draw_pointcloud: Sensor names whose point clouds should be visualized.
        :type draw_pointcloud: list[str] | None
        :param executor: ROS 2 executor for contact-sensor publisher nodes.
        :type executor: MultiThreadedExecutor | None
        :returns: Tuple of ``(robot, ros2_control_interfaces)``.
        :rtype: tuple[SingleArticulation, dict[str, str | list[str]]]
        """
        if importer is not None:
            self.urdf_importer = importer
        elif self.urdf_importer is not None:
            self.urdf_importer.robot_description = robot_description
        else:
            self.urdf_importer = PxIsaacSimUrdfImporter(
                stage=self.stage, robot_description=robot_description
            )
        position = position or [0.0, 0.0, 0.0]
        orientation = orientation or [1.0, 0.0, 0.0, 0.0]

        if executor is not None:
            self.urdf_importer.executor = executor

        robot = self.urdf_importer.import_robot(
            xacro_mappings=xacro_mappings,
            robot_position=position,
            robot_orientation=orientation,
            force_overwrite=force_overwrite,
            import_config_parameters=import_config_parameters,
            namespace=namespace,
            draw_pointcloud=draw_pointcloud or [],
        )
        self.world.scene.add(robot)
        ros2_control_interfaces = self.urdf_importer.get_ros2_control_interfaces()

        return robot, ros2_control_interfaces

    def setup_sim_robot_interface(
        self,
        sim_robot_interface_name: str,
        **kwargs,
    ) -> Node:
        """Instantiate a single robot-interface node by fully-qualified class path.

        :param sim_robot_interface_name: Dotted class path, e.g.
            ``"px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface"``.
        :type sim_robot_interface_name: str
        :param kwargs: Keyword arguments forwarded to the class constructor.
        :returns: Instantiated ROS 2 node.
        :rtype: rclpy.node.Node
        """
        sim_robot_interface_class = import_class(sim_robot_interface_name)
        sim_robot_interface = sim_robot_interface_class(**kwargs)
        return sim_robot_interface

    def setup_all_sim_robot_interfaces(
        self,
        sim_robot_interface_names: list[str],
        param_lists: dict[str, list[Any]],
    ) -> list[Node]:
        """Instantiate robot-interface nodes for multiple robots.

        :param sim_robot_interface_names: Per-robot dotted class paths. ``None``
            entries are skipped.
        :type sim_robot_interface_names: list[str]
        :param param_lists: Dict mapping constructor parameter names to
            per-robot value lists (same length as *sim_robot_interface_names*).
        :type param_lists: dict[str, list]
        :returns: List of instantiated ROS 2 nodes (``None`` entries excluded).
        :rtype: list[rclpy.node.Node]
        """
        sim_robot_interfaces = []
        for idx, interface_name in enumerate(sim_robot_interface_names):
            if interface_name is not None:
                kwargs_for_name = {
                    param_name: values[idx]
                    for param_name, values in param_lists.items()
                }
                sim_robot_interfaces.append(
                    self.setup_sim_robot_interface(interface_name, **kwargs_for_name)
                )
        return sim_robot_interfaces

    def create_scene(self, scene_description: str | None = None):
        """Load a scene USD or create a default ground-plane scene.

        If *scene_description* is ``None`` or the file does not exist, a
        ground plane with a distant light is created. HTTP URLs are accepted
        and skipped for existence checks.

        :param scene_description: Absolute path or HTTP URL to a USD scene
            file. ``None`` creates the default scene.
        :type scene_description: str | None
        """
        # TODO: add option for scene position and orientation and scene scale

        def create_default_scene():
            # Create ground plane
            physics_material = isaacsim_api.materials.physics_material.PhysicsMaterial(
                prim_path="/World/Physics/GroundPlaneMaterial",
                dynamic_friction=0.5,
                static_friction=0.5,
                restitution=0.8,
            )
            self.world.scene.add(
                isaacsim_api.objects.ground_plane.GroundPlane(
                    prim_path="/World/Scene/GroundPlane",
                    name="ground",
                    z_position=0.0,
                    physics_material=physics_material,
                )
            )
            # Add distant light
            isaacsim_utils.prims.create_prim(
                "/World/Scene/DefaultLight",
                "DistantLight",
                attributes={"inputs:intensity": 1000.0},
                orientation=isaacsim_utils.rotations.euler_angles_to_quat(
                    (0, 45, 90), degrees=True
                ),
            )

        if scene_description is None:
            create_default_scene()
            return

        if scene_description.startswith("http"):
            is_valid = is_usd_filepath_valid(
                scene_description, check_existence=False, allow_none=False
            )
            exists = True
        else:
            is_valid, exists = is_usd_filepath_valid(
                scene_description, check_existence=True, allow_none=False
            )

        if is_valid and exists:
            position = [0.0, 0.0, 0.0]
            orientation = [1.0, 0.0, 0.0, 0.0]
            isaacsim_utils.prims.create_prim(
                "/World/Scene",
                "Xform",
                position=position,
                orientation=orientation,
            )
            isaacsim_utils.prims.add_reference_to_stage(
                usd_path=scene_description,
                prim_path="/World/Scene",
                prim_type="Xform",
            )
        else:
            if is_valid:
                carb.log_warn(
                    f"Cannot import scene from {scene_description} because the file does not exist. Creating simple default scene instead"
                )
            create_default_scene()
