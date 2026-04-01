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


"""URDF/xacro-to-USD importer and sensor configurator for Isaac Sim.

Converts URDF/xacro robot descriptions to USD, loads them into the active
USD stage, and attaches camera, lidar and contact sensors together with
their ROS 2 publishers as declared via ``<isaacsim_sensor>`` tags.
"""

from __future__ import annotations

import os
import xacro
import json
import yaml
import carb
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from pxr.Usd import Stage

import omni.kit.commands
from isaacsim.asset.importer.urdf import _urdf
from isaacsim.core.utils.rotations import euler_angles_to_quat
import isaacsim.core.utils.prims as prims_utils
from isaacsim.core.prims import SingleArticulation

# from omni.kit.widget.stage.export_utils import export

from utils.file_validation import (
    is_robot_description_filepath_valid,
    is_usd_filepath_valid,
    ROBOT_DESCRIPTION_EXTS,
)
from sensors.camera import create_camera
from sensors.contact import create_contact_sensor
from sensors.lidar import create_lidar
from sensors.ros import attach_publisher


class PxIsaacSimUrdfImporter:
    """Converts URDF/xacro robot descriptions to USD and imports them into Isaac Sim.

    Handles the full pipeline: xacro → URDF → USD conversion, USD stage
    loading, joint-drive property customisation via ``<isaac_drive_api>`` URDF
    tags, sensor creation from ``<isaacsim_sensor>`` tags, and extraction of
    ``ros2_control`` interface information.
    """

    def __init__(
        self, stage: Stage, robot_description: str | Path, usd_path: str | None = None
    ):
        """Initialize the importer.

        :param stage: Active USD stage into which the robot will be loaded.
        :type stage: pxr.Usd.Stage
        :param robot_description: Path to a ``.urdf`` or ``.xacro`` file.
        :type robot_description: str | pathlib.Path
        :param usd_path: Target USD output path. Defaults to
            ``<robot_description_stem>.usdc`` next to the source file.
        :type usd_path: str | None
        :raises ValueError: If *robot_description* or *usd_path* has an
            invalid extension or the source file does not exist.
        """
        self.stage = stage
        self.robot_description = robot_description
        self.usd_path = usd_path
        self.executor = None
        self.contact_sensor_publishers = []

    @property
    def robot_description(self):
        return self._robot_description

    @robot_description.setter
    def robot_description(self, value: str | Path):
        is_valid, exists = is_robot_description_filepath_valid(
            value, check_existence=True, allow_none=False
        )
        if is_valid and exists:
            self._robot_description = Path(value)
        else:
            if is_valid:
                raise ValueError(f"Robot description file {value} does not exist.")
            else:
                raise ValueError(f"Invalid robot description file: {value}")

    @property
    def usd_path(self):
        return self._usd_path

    @usd_path.setter
    def usd_path(self, value: str | Path | None):
        if is_usd_filepath_valid(value, check_existence=False, allow_none=True):
            if value is None:
                self._usd_path = self.robot_description.with_name(
                    self.robot_description.name.split(".", 1)[0] + ".usdc"
                )
            else:
                self._usd_path = Path(value)
        else:
            raise ValueError(f"Invalid file extension for USD path: {value}")

    def import_robot(
        self,
        xacro_mappings: dict = {},
        robot_position: list[float] = [0.0, 0.0, 0.0],
        robot_orientation: list[float] = [1.0, 0.0, 0.0, 0.0],
        force_overwrite: bool = True,
        namespace: str | None = None,
        draw_pointcloud: list[str] = [],
        import_config_parameters: dict | None = None,
    ):
        """Convert the robot description to USD, load it into the stage and add sensors.

        :param xacro_mappings: Substitution mappings for xacro processing.
        :type xacro_mappings: dict
        :param robot_position: Spawn position ``[x, y, z]`` in meters.
        :type robot_position: list[float]
        :param robot_orientation: Spawn orientation as quaternion ``[w, x, y, z]``.
        :type robot_orientation: list[float]
        :param force_overwrite: Re-generate the USD file even if it already exists.
        :type force_overwrite: bool
        :param namespace: ROS 2 namespace for sensor publisher nodes.
            Defaults to the robot prim name (lower-cased).
        :type namespace: str | None
        :param draw_pointcloud: Sensor prim names whose point cloud should be
            rendered in the viewport.
        :type draw_pointcloud: list[str]
        :returns: Initialised :class:`~isaacsim.core.prims.SingleArticulation`.
        :rtype: isaacsim.core.prims.SingleArticulation
        """
        carb.log_info(f"Importing robot from {self.robot_description}")
        # Convert .xacro to .urdf
        if self.robot_description.suffix == ".xacro":
            carb.log_info(f"Converting {self.robot_description} to .urdf file")
            self.xacro_to_urdf(xacro_mappings=xacro_mappings)

        # Import robot from .urdf and save as USD
        # TODO: Use import_config --> e.g. fix base parameter
        if import_config_parameters is not None:
            import_config = PxIsaacSimUrdfImporter.get_import_config(**import_config_parameters)
        else:
            import_config = PxIsaacSimUrdfImporter.get_import_config()

        robot_name = self.urdf_to_usd(import_config=import_config, force_overwrite=force_overwrite)

        # Load the robot USD into the simulation
        robot_prim_path = omni.usd.get_stage_next_free_path(
            self.stage,
            f"/World/Robots/{robot_name}",
            False,
        )
        prims_utils.create_prim(
            robot_prim_path,
            "Xform",
            position=robot_position,
            orientation=robot_orientation,
        )
        prims_utils.add_reference_to_stage(
            usd_path=str(self.usd_path),
            prim_path=robot_prim_path,
            prim_type="Xform",
        )

        # Add sensors to the robot
        self.import_sensors_from_urdf(
            robot_prim_path=robot_prim_path,
            namespace=namespace,
            draw_pointcloud=draw_pointcloud,
        )

        # TODO: Last step: Save modified articulation as USDC (sensors, joint drive attributes) --> see lidar.py

        # robot_prim_path is the path to the robot prim at initialization, but after initializaten, robot.prim_path returns
        # the path to its articulation root prim (<robot_prim_path>/base_link in most cases)
        # TODO: Test if articulation root still has to be changed
        robot = SingleArticulation(
            prim_path=robot_prim_path,
            name=robot_prim_path.split("/")[-1],
        )
        return robot

    def xacro_to_urdf(
        self, xacro_path: str | Path | None = None, xacro_mappings: dict = {}
    ) -> str:
        """Process an xacro file and write the resulting URDF next to it.

        Updates :attr:`robot_description` to point to the generated URDF file.

        :param xacro_path: Path to the ``.xacro`` file. Defaults to
            :attr:`robot_description`.
        :type xacro_path: str | pathlib.Path | None
        :param xacro_mappings: Substitution key-value pairs passed to xacro.
        :type xacro_mappings: dict
        :raises ValueError: If *xacro_path* does not have a ``.xacro`` extension.
        """
        # Define the .urdf file path
        if xacro_path is None:
            xacro_path = self.robot_description
        urdf_path = Path(xacro_path).with_name(
            xacro_path.name.split(".", 1)[0] + ".urdf"
        )

        # Ensure the output directory exists
        urdf_path.parent.mkdir(parents=True, exist_ok=True)

        # Process the .xacro file and write to .urdf file
        if xacro_path.suffix != ".xacro":
            raise ValueError(
                f"File {xacro_path} does not have the '.xacro' file extension "
                + "and therefore cannot be processed with xacro."
            )
        xacro_file = xacro.process_file(xacro_path, mappings=xacro_mappings)
        xacro_content = xacro_file.toprettyxml(indent="    ")
        with open(urdf_path, "w") as f:
            f.write(xacro_content)

        # Set the robot description to the new .urdf file path, the .xacro file is no longer needed
        self.robot_description = urdf_path

    def urdf_to_usd(
        self,
        usd_path: str | Path | None = None,
        import_config: _urdf.ImportConfig = None,
        force_overwrite: bool = True,
    ) -> str:
        """Parse the URDF and export it as a USD file.

        Applies joint-drive property overrides from ``<isaac_drive_api>`` tags
        before invoking the Isaac Sim URDF importer command.

        :param usd_path: Destination USD path. Defaults to :attr:`usd_path`.
        :type usd_path: str | pathlib.Path | None
        :param import_config: Isaac Sim import configuration. A default config
            is created via :meth:`get_import_config` if ``None``.
        :type import_config: isaacsim.asset.importer.urdf._urdf.ImportConfig | None
        :param force_overwrite: Overwrite the USD if it already exists. Should be ``True``
            if anything in the robot description changed, but needs to be ``False`` 
            if a second instance of the same robot is added to the scene.
        :type force_overwrite: bool
        :returns: Robot model name as parsed from the URDF.
        :rtype: str
        """
        # Define the USD file path
        self.usd_path = Path(usd_path) if usd_path is not None else None

        # Ensure the output directory exists
        self.usd_path.parent.mkdir(parents=True, exist_ok=True)

        # Create URDF import config
        # TODO: Give options to customize the import config
        if import_config is None:
            import_config = PxIsaacSimUrdfImporter.get_import_config()

        # Parse the .urdf file
        _, robot_model = omni.kit.commands.execute(
            "URDFParseFile",
            import_config=import_config,
            urdf_path=self.robot_description,
        )

        # Adjust values for joint drive properties before importing the robot
        urdf_root = ET.parse(self.robot_description).getroot()
        robot_model = self.adjust_joint_drive_properties(
            urdf_root=urdf_root, urdf_robot=robot_model
        )

        if not self.usd_path.is_file() or force_overwrite:
            omni.kit.commands.execute(
                "URDFImportRobot",
                urdf_path=str(self.robot_description),
                import_config=import_config,
                urdf_robot=robot_model,
                dest_path=str(self.usd_path),
            )

        # TODO: Get joint command / state topic etc. as in lola_omniverse

        return robot_model.name

    @staticmethod
    def get_import_config(
        make_default_prim: bool = True,
        fix_base: bool = False,
        collision_from_visuals: bool = False,
        merge_fixed_joints: bool = True,
        self_collision: bool = False,
        density: float = 0.0,
        distance_scale: float = 1.0,
        default_drive_type: int = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION,
        default_drive_strength: float = 1e3,
        default_position_drive_damping: float = 1e2,
        replace_cylinders_with_capsules: bool = False,
        convex_decomposition: bool = False,
        import_inertia_tensor: bool = True,
        parse_mimic: bool = True,
        create_physics_scene: bool = False,
        up_vector: tuple[int, int, int] = (0, 0, 1),
    ) -> _urdf.ImportConfig:
        """Build and return an Isaac Sim URDF import configuration.

        All parameters correspond directly to ``ImportConfig`` setter calls.
        Refer to the Isaac Sim documentation for detailed semantics.

        :param make_default_prim: Set the imported robot as the stage default prim.
        :type make_default_prim: bool
        :param fix_base: Fix the robot base link (no free-floating root joint).
        :type fix_base: bool
        :param collision_from_visuals: Generate collision geometry from visual meshes.
        :type collision_from_visuals: bool
        :param merge_fixed_joints: Collapse fixed joints into parent links.
        :type merge_fixed_joints: bool
        :param self_collision: Enable self-collision between robot links.
        :type self_collision: bool
        :param density: Default link density (kg/m³). ``0`` keeps URDF values.
        :type density: float
        :param distance_scale: Uniform scale factor applied to all distances.
        :type distance_scale: float
        :param default_drive_type: Default joint drive target type.
        :type default_drive_type: int
        :param default_drive_strength: Default position-drive stiffness.
        :type default_drive_strength: float
        :param default_position_drive_damping: Default position-drive damping.
        :type default_position_drive_damping: float
        :param replace_cylinders_with_capsules: Use capsules instead of cylinders.
        :type replace_cylinders_with_capsules: bool
        :param convex_decomposition: Apply convex decomposition to meshes.
        :type convex_decomposition: bool
        :param import_inertia_tensor: Import inertia tensors from URDF.
        :type import_inertia_tensor: bool
        :param parse_mimic: Parse ``<mimic>`` joint tags.
        :type parse_mimic: bool
        :param create_physics_scene: Create a physics scene prim in the stage.
        :type create_physics_scene: bool
        :param up_vector: World up-axis vector, default ``(0, 0, 1)`` for Z-up.
        :type up_vector: tuple[int, int, int]
        :returns: Configured :class:`~isaacsim.asset.importer.urdf._urdf.ImportConfig`.
        :rtype: isaacsim.asset.importer.urdf._urdf.ImportConfig
        """
        # TODO: test default_drive_type input int parameter
        _, import_config = omni.kit.commands.execute("URDFCreateImportConfig")
        import_config.set_merge_fixed_joints(merge_fixed_joints)
        import_config.set_replace_cylinders_with_capsules(
            replace_cylinders_with_capsules
        )
        import_config.set_convex_decomp(convex_decomposition)
        import_config.set_import_inertia_tensor(import_inertia_tensor)
        import_config.set_fix_base(fix_base)
        import_config.set_self_collision(self_collision)
        import_config.set_density(density)
        import_config.set_distance_scale(distance_scale)
        # Options: JOINT_DRIVE_POSITION, JOINT_DRIVE_VELOCITY
        import_config.set_default_drive_type(default_drive_type)
        import_config.set_default_drive_strength(default_drive_strength)
        import_config.set_default_position_drive_damping(default_position_drive_damping)
        import_config.set_up_vector(*up_vector)
        import_config.set_make_default_prim(make_default_prim)
        import_config.set_parse_mimic(parse_mimic)
        import_config.set_create_physics_scene(create_physics_scene)
        import_config.set_collision_from_visuals(collision_from_visuals)
        return import_config

    def adjust_joint_drive_properties(
        self, urdf_root: ET.Element, urdf_robot: _urdf.UrdfRobot
    ) -> _urdf.UrdfRobot:
        """Apply ``<isaac_drive_api>`` overrides to joint drive properties.

        Reads optional ``<isaac_drive_api>`` child elements from each
        ``<joint>`` in the URDF and patches the corresponding parsed robot
        model in-place. Supported attributes: ``friction``, ``target_type``
        (``"position"`` | ``"velocity"``), ``drive_type``
        (``"force"`` | ``"acceleration"``), ``strength``, ``damping``,
        ``natural_frequency``, and ``damping_ratio``.

        :param urdf_root: Root XML element of the parsed URDF tree.
        :type urdf_root: xml.etree.ElementTree.Element
        :param urdf_robot: Parsed robot model returned by ``URDFParseFile``.
        :type urdf_robot: isaacsim.asset.importer.urdf._urdf.UrdfRobot
        :returns: Modified *urdf_robot* with updated drive properties.
        :rtype: isaacsim.asset.importer.urdf._urdf.UrdfRobot
        """
        for joint in urdf_root.findall("joint"):
            isaac_drive_api = joint.find("./isaac_drive_api")
            if isaac_drive_api is not None:
                api_attributes = isaac_drive_api.attrib
                urdf_joint = urdf_robot.joints[joint.get("name")]

                # Set joint friction
                if "friction" in api_attributes:
                    urdf_joint.dynamics.set_friction(float(api_attributes["friction"]))

                # Set position or velocity drive
                if "target_type" in api_attributes:
                    target_type = api_attributes["target_type"]
                    # TODO: Check if ros2_control command_interface/state_interface is the same
                    if "position" in target_type:
                        urdf_joint.drive.set_target_type(
                            _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
                        )
                    elif "velocity" in target_type:
                        urdf_joint.drive.set_target_type(
                            _urdf.UrdfJointTargetType.JOINT_DRIVE_VELOCITY
                        )
                    else:
                        carb.log_warn(
                            f"Target type {target_type} for joint '{joint.get('name')}' from "
                            + f"'{urdf_robot.name}' URDF is not supported for the joint drive. "
                            + "It must be 'position' or 'velocity'."
                        )

                # Set force or acceleration drive
                if "drive_type" in api_attributes:
                    drive_type = api_attributes["drive_type"]
                    if "force" in drive_type:
                        urdf_joint.drive.set_drive_type(
                            _urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE
                        )
                    elif "acceleration" in drive_type:
                        urdf_joint.drive.set_drive_type(
                            _urdf.UrdfJointDriveType.JOINT_DRIVE_ACCELERATION
                        )
                    else:
                        carb.log_warn(
                            f"Drive type {drive_type} for joint '{joint.get('name')}' from "
                            + f"'{urdf_robot.name}' URDF is not supported for the joint drive. "
                            + "It must be 'force' or 'acceleration'."
                        )

                # Set damping and drive strength from explicit attributes or natural frequency and damping ratio
                if "strength" in api_attributes or "damping" in api_attributes:
                    if "strength" in api_attributes:
                        urdf_joint.drive.set_strength(float(api_attributes["strength"]))
                    if "damping" in api_attributes:
                        urdf_joint.drive.set_damping(float(api_attributes["damping"]))
                elif (
                    "natural_frequency" in api_attributes
                    or "damping_ratio" in api_attributes
                ):
                    m_eq = 1
                    if (
                        urdf_joint.drive.drive_type
                        == _urdf.UrdfJointDriveType.JOINT_DRIVE_FORCE
                    ):
                        m_eq = urdf_joint.inertia

                    if "natural_frequency" in api_attributes:
                        # Only continue if value changed
                        natural_frequency = float(api_attributes["natural_frequency"])
                        if natural_frequency != urdf_joint.drive.natural_frequency:
                            urdf_joint.drive.natural_frequency = natural_frequency

                            # Compute drive strength and only continue if it changed
                            strength = _urdf.acquire_urdf_interface().compute_natural_stiffness(
                                urdf_robot, urdf_joint.name, natural_frequency
                            )
                            if strength != urdf_joint.drive.strength:
                                urdf_joint.drive.strength = strength

                                # Only apply damping for position drive joint
                                if (
                                    urdf_joint.drive.target_type
                                    == _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
                                ):
                                    if "damping_ratio" in api_attributes:
                                        urdf_joint.drive.damping_ratio = float(
                                            api_attributes["damping_ratio"]
                                        )
                                    urdf_joint.drive.damping = (
                                        2
                                        * m_eq
                                        * urdf_joint.drive.natural_frequency
                                        * urdf_joint.drive.damping_ratio
                                    )

                    elif "damping_ratio" in api_attributes:
                        urdf_joint.drive.damping_ratio = float(
                            api_attributes["damping_ratio"]
                        )
                        urdf_joint.drive.damping = (
                            2
                            * m_eq
                            * urdf_joint.drive.natural_frequency
                            * urdf_joint.drive.damping_ratio
                        )
                urdf_robot.joints[joint.get("name")] = urdf_joint
        return urdf_robot

    def import_sensors_from_urdf(
        self,
        robot_prim_path: str,
        namespace: str | None = None,
        draw_pointcloud: list[str] = [],
    ) -> None:
        """Parse ``<isaacsim_sensor>`` tags from the URDF and create sensor prims.

        Supported sensor types: ``"camera"``, ``"lidar"``, ``"contact"``.
        Each sensor is placed relative to its parent link prim and wired to
        the ROS 2 topics declared in nested ``<stream>/<topic>`` elements.

        :param robot_prim_path: USD path of the robot root prim.
        :type robot_prim_path: str
        :param namespace: ROS 2 namespace for publisher nodes. Falls back to
            the robot prim name (lower-cased).
        :type namespace: str | None
        :param draw_pointcloud: Sensor names whose point cloud should be
            visualized in the viewport.
        :type draw_pointcloud: list[str]
        """
        urdf_root = ET.parse(self.robot_description).getroot()

        # Iterate through all sensor elements
        for sensor in urdf_root.findall("isaacsim_sensor"):
            sensor_type = sensor.get("type")
            if not sensor_type in ["lidar", "camera", "contact"]:
                carb.log_warn(
                    f"Sensor type '{sensor_type}' currently not supported when importing from URDF."
                )
                continue

            # Find path to parent link
            parent = sensor.find("parent")
            sensor_prim_path = None
            sensor_prim_name = sensor.get("name")
            matching_prim = prims_utils.get_first_matching_child_prim(
                prim_path=robot_prim_path,
                predicate=lambda path: path.split("/")[-1] == parent.get("link"),
            )
            if matching_prim is not None:
                matching = matching_prim.GetPath()
            else:
                carb.log_error(
                    f"There is no link '{parent.get('link')}' in the URDF - please check the 'parent' element in sensor '{sensor_prim_name}'."
                )
            sensor_prim_path = f"{matching}/{sensor_prim_name}"

            # Get sensor pose
            origin = sensor.find("origin")
            sensor_translation = [0.0, 0.0, 0.0]
            sensor_orientation = [1.0, 0.0, 0.0, 0.0]

            # TODO: Find other places to use walrus (:=)
            if origin is not None:
                if (xyz := origin.get("xyz")) is not None:
                    sensor_translation = [float(v) for v in xyz.split()]
                if (rpy := origin.get("rpy")) is not None:
                    sensor_orientation = euler_angles_to_quat(
                        euler_angles=[float(v) for v in rpy.split()],
                        degrees=False,
                        extrinsic=True,
                    )

            # Get global config if it is defined
            global_config_path = None
            if (global_config := sensor.find("config")) is not None:
                global_config_path = PxIsaacSimUrdfImporter.resolve_path(
                    global_config.get("file")
                )

            # TODO: disable rigid body if it is / contains rigid body (is now child of link and attached to it)
            usd = sensor.find("usd")
            if use_usd := (usd is not None):
                usd_file = PxIsaacSimUrdfImporter.resolve_path(usd.get("file"))
                prims_utils.add_reference_to_stage(
                    usd_path=str(usd_file),
                    prim_path=sensor_prim_path,
                    prim_type=usd.get("type", "Xform"),
                )
                carb.log_info(
                    f"Reference sensor USD file {usd_file} at prim path {sensor_prim_path}"
                )

            node_namespace = (
                namespace
                if namespace is not None
                else robot_prim_path.split("/")[-1].lower()
            )
            if sensor_type == "camera":
                self._import_camera_sensor(
                    sensor=sensor,
                    sensor_prim_path=sensor_prim_path,
                    sensor_prim_name=sensor_prim_name,
                    sensor_translation=sensor_translation,
                    sensor_orientation=sensor_orientation,
                    usd_used=use_usd,
                    node_namespace=node_namespace,
                    global_config_path=global_config_path,
                    draw_pointcloud=sensor_prim_name in draw_pointcloud,
                )
            elif sensor_type == "lidar":
                self._import_lidar_sensor(
                    sensor=sensor,
                    sensor_prim_path=sensor_prim_path,
                    sensor_prim_name=sensor_prim_name,
                    sensor_translation=sensor_translation,
                    sensor_orientation=sensor_orientation,
                    usd_used=use_usd,
                    node_namespace=node_namespace,
                    global_config_path=global_config_path,
                    draw_pointcloud=sensor_prim_name in draw_pointcloud,
                )
            elif sensor_type == "contact":
                self._import_contact_sensor(
                    sensor=sensor,
                    sensor_prim_path=sensor_prim_path,
                    sensor_prim_name=sensor_prim_name,
                    sensor_translation=sensor_translation,
                    node_namespace=node_namespace,
                )

    @staticmethod
    def resolve_path(path: str) -> Path | None:
        """Resolve a ``package://`` URI or validate an absolute / HTTP path.

        :param path: A ``package://<pkg>/<rel>`` URI, an absolute filesystem
            path, or an HTTP URL.
        :type path: str
        :returns: Resolved :class:`~pathlib.Path`, or ``None`` if the path
            cannot be resolved or does not exist.
        :rtype: pathlib.Path | None
        """
        if path.startswith("package://"):
            package_name, _, path_rest = path.removeprefix("package://").partition("/")
            package_path = get_package_share_directory(package_name)
            path = f"{package_path}/{path_rest}"

        if path.startswith("http") or (os.path.isabs(path) and os.path.exists(path)):
            return Path(path)
        else:
            carb.log_warn(
                f"Path '{path}' does not exist or is not defined correctly. "
                + "It has to be an http link or the absolute path to an existing directory or file."
            )

    def _import_camera_sensor(
        self,
        sensor: ET.Element,
        sensor_prim_path: str,
        sensor_prim_name: str,
        sensor_translation: list[float],
        sensor_orientation: list[float],
        usd_used: bool,
        node_namespace: str,
        global_config_path: str | None = None,
        draw_pointcloud: bool = False,
    ):
        """Create camera prims and attach ROS 2 publishers for one ``<isaacsim_sensor type="camera">`` element.

        Iterates over all ``<stream>`` children, resolves the prim path for
        each stream (using ``relative_prim_path``, auto-naming, or the sensor
        path itself), creates a :class:`~isaacsim.sensors.camera.Camera` prim
        via :func:`~sensors.camera.create_camera`, and wires up every
        ``<topic>`` via :func:`~sensors.ros.attach_publisher`.

        :param sensor: ``<isaacsim_sensor>`` XML element for this camera.
        :type sensor: xml.etree.ElementTree.Element
        :param sensor_prim_path: Prim path for the sensor.
        :type sensor_prim_path: str
        :param sensor_prim_name: Sensor name used for prim naming and default frame id.
        :type sensor_prim_name: str
        :param sensor_translation: Position offset ``[x, y, z]`` from the parent link.
        :type sensor_translation: list[float]
        :param sensor_orientation: Orientation quaternion ``[w, x, y, z]``.
        :type sensor_orientation: list[float]
        :param usd_used: Whether a USD reference was already loaded at *sensor_prim_path*.
        :type usd_used: bool
        :param node_namespace: ROS 2 namespace for publisher nodes.
        :type node_namespace: str
        :param global_config_path: Sensor-level config file path (overridden by
            per-stream ``<config>`` elements).
        :type global_config_path: pathlib.Path | None
        :param draw_pointcloud: Visualize the point cloud in the viewport.
        :type draw_pointcloud: bool
        """
        streams = sensor.findall("stream")
        configs = [s.find("config") for s in streams]

        for stream, config in zip(streams, configs):
            stream_type = stream.get("type")

            relative_prim_path = stream.get("relative_prim_path")
            if relative_prim_path is not None:
                stream_prim_path = f"{sensor_prim_path}/{relative_prim_path}"
                stream_prim_name = (
                    f"{sensor_prim_name}_{relative_prim_path.split('/')[-1]}"
                )
            elif usd_used:  # TODO check why if usd used automatically warning
                carb.log_warn(
                    f"There is no 'Camera' prim at path {relative_prim_path} in the given USD file. Cannot create the {stream_type} camera stream."
                )
                continue
            elif len(streams) > 1:
                stream_prim_path = (
                    f"{sensor_prim_path}/{sensor_prim_name}_{stream_type}_stream"
                )
                if any(configs):
                    stream_prim_path = omni.usd.get_stage_next_free_path(
                        self.stage,
                        stream_prim_path,
                        False,
                    )
                stream_prim_name = stream_prim_path.split("/")[-1]
            else:
                stream_prim_path = sensor_prim_path
                stream_prim_name = sensor_prim_name

            if (
                not prims_utils.is_prim_path_valid(stream_prim_path)
                or prims_utils.get_prim_type_name(stream_prim_path) != "Camera"
            ):
                # TODO What to do if prim other than Camera exists at path
                config_data = None
                if config is not None or global_config_path is not None:
                    config_file_path = global_config_path
                    if config is not None:
                        config_file_path = PxIsaacSimUrdfImporter.resolve_path(
                            config.get("file")
                        )
                    if (
                        config_file_path.suffix == ".json"
                        and config_file_path.is_file()
                    ):
                        with open(config_file_path, "r") as config_file:
                            config_data = json.load(config_file)
                    elif (
                        config_file_path.suffix in (".yaml", ".yml")
                        and config_file_path.is_file()
                    ):
                        with open(config_file_path, "r") as config_file:
                            config_data = yaml.safe_load(config_file)
                camera = create_camera(
                    prim_path=stream_prim_path,
                    name=stream_prim_name,
                    translation=sensor_translation,
                    orientation=sensor_orientation,
                    config=config_data,
                )
            else:
                if config is not None:
                    carb.log_warn(
                        f"Ignoring config for {stream_prim_name} stream of sensor {sensor_prim_name}"
                        + f", because a camera already exists at {stream_prim_path}"
                    )
                camera = create_camera(stream_prim_path, stream_prim_name)

            topics = stream.findall("topic")
            for t in topics:
                try:
                    topic_name = t.attrib["name"]
                    msg_type = t.attrib["msg_type"]

                    if (frame_id := t.get("frame_id")) is None:
                        frame_id = sensor_prim_name

                    attach_publisher(
                        sensor=camera,
                        topic_name=topic_name,
                        node_namespace=node_namespace,
                        msg_type=msg_type,
                        frame_id=frame_id,
                        is_depth=stream_type == "depth",
                        draw_pointcloud=draw_pointcloud,
                    )
                except KeyError:
                    carb.log_warn(
                        f"Cannot create all topics for camera stream {stream_prim_name}. "
                        + "Both attributes 'name' and 'msg_type' need to be specified for every topic."
                    )

    def _import_lidar_sensor(
        self,
        sensor: ET.Element,
        sensor_prim_path: str,
        sensor_prim_name: str,
        sensor_translation: list[float],
        sensor_orientation: list[float],
        usd_used: bool,
        node_namespace: str,
        global_config_path: str | None = None,
        draw_pointcloud: bool = False,
    ):
        """Create RTX lidar prims and attach ROS 2 publishers for one ``<isaacsim_sensor type="lidar">`` element.

        Iterates over all ``<stream>`` children, resolves the prim path,
        creates an "OmniLidar" prim wrapped with :class:`~isaacsim.sensors.rtx.LidarRtx` via
        :func:`~sensors.lidar.create_lidar` (with optional config file), and
        wires up every ``<topic>`` via :func:`~sensors.ros.attach_publisher`.

        :param sensor: ``<isaacsim_sensor>`` XML element for this lidar.
        :type sensor: xml.etree.ElementTree.Element
        :param sensor_prim_path: Prim path for the sensor.
        :type sensor_prim_path: str
        :param sensor_prim_name: Sensor name used for prim naming and default frame id.
        :type sensor_prim_name: str
        :param sensor_translation: Position offset ``[x, y, z]`` from the parent link.
        :type sensor_translation: list[float]
        :param sensor_orientation: Orientation quaternion ``[w, x, y, z]``.
        :type sensor_orientation: list[float]
        :param usd_used: Whether a USD reference was already loaded at *sensor_prim_path*.
        :type usd_used: bool
        :param node_namespace: ROS 2 namespace for publisher nodes.
        :type node_namespace: str
        :param global_config_path: Sensor-level config file path (overridden by
            per-stream ``<config>`` elements).
        :type global_config_path: pathlib.Path | None
        :param draw_pointcloud: Visualize the lidar point cloud in the viewport.
        :type draw_pointcloud: bool
        """
        # TODO: Compare to camera import and avoid duplicate code
        # TODO: Add (lidar) sensor even without stream element --> case "not streams"

        streams = sensor.findall("stream")
        configs = [s.find("config") for s in streams]
        for stream, config in zip(streams, configs):
            stream_type = stream.get("type")

            relative_prim_path = stream.get("relative_prim_path")
            if relative_prim_path is not None:
                stream_prim_path = f"{sensor_prim_path}/{relative_prim_path}"
                stream_prim_name = (
                    f"{sensor_prim_name}_{relative_prim_path.split('/')[-1]}"
                )
            elif usd_used:  # TODO check why if usd used automatically warning
                carb.log_warn(
                    f"There is no 'OmniLidar' prim at path {relative_prim_path} in the given USD file. Cannot create the {stream_type} lidar stream."
                )
                continue
            elif len(streams) > 1:  # TODO have usd_used case like in camera import?
                stream_prim_path = (
                    f"{sensor_prim_path}/{sensor_prim_name}_{stream_type}_stream"
                )
                if any(configs):
                    stream_prim_path = omni.usd.get_stage_next_free_path(
                        self.stage,
                        stream_prim_path,
                        False,
                    )
                stream_prim_name = stream_prim_path.split("/")[-1]
            else:
                stream_prim_path = sensor_prim_path
                stream_prim_name = sensor_prim_name

            if (
                not prims_utils.is_prim_path_valid(stream_prim_path)
                or prims_utils.get_prim_type_name(stream_prim_path) != "OmniLidar"
            ):
                config_file_path = None
                if config is not None or global_config_path is not None:
                    config_file_path = global_config_path
                    if config is not None:
                        config_file_path = PxIsaacSimUrdfImporter.resolve_path(
                            config.get("file")
                        )

                lidar = create_lidar(
                    prim_path=stream_prim_path,
                    name=stream_prim_name,
                    translation=sensor_translation,
                    orientation=sensor_orientation,
                    config_path=config_file_path,
                )
            else:
                if config is not None:
                    carb.log_warn(
                        f"Ignoring config for {stream_prim_name} stream of sensor {sensor_prim_name}"
                        + f", because a lidar already exists at {stream_prim_path}"
                    )
                lidar = create_lidar(stream_prim_path, stream_prim_name)

            topics = stream.findall("topic")
            # TODO: Somehow cannot attach laserscan and pointcloud publishers at the same time for one lidar sensor
            # single pointcloud works, laserscan works, pointcloud + laserscan does not work, pointcloud + pointcloud does not work
            # two robots with one pointcloud each works
            # "does not work" means no lidar topics are there in ros2 topic list but no errors either
            for topic in topics:
                try:
                    topic_name = topic.attrib["name"]
                    msg_type = topic.attrib["msg_type"]

                    if (frame_id := topic.get("frame_id")) is None:
                        frame_id = sensor_prim_name

                    attach_publisher(
                        sensor=lidar,
                        topic_name=topic_name,
                        node_namespace=node_namespace,
                        msg_type=msg_type,
                        frame_id=frame_id,
                        draw_pointcloud=draw_pointcloud,
                    )
                except KeyError:
                    carb.log_warn(
                        f"Cannot create all topics for lidar stream {stream_prim_name}. "
                        + "Both attributes 'name' and 'msg_type' need to be specified for every topic."
                    )

    def _import_contact_sensor(
        self,
        sensor: ET.Element,
        sensor_prim_path: str,
        sensor_prim_name: str,
        sensor_translation: list[float],
        node_namespace: str,
    ):
        """Create a contact sensor prim and attach ROS 2 publishers for one ``<isaacsim_sensor type="contact">`` element.

        Reads optional ``<parameter frequency="..." threshold_min="..." threshold_max="..."/>``
        attributes, creates a :class:`~isaacsim.sensors.physics.ContactSensor` prim
        via :func:`~sensors.contact.create_contact_sensor`, and wires up every
        ``<topic>`` inside ``<stream>`` elements via
        :func:`~sensors.ros.attach_publisher`. Resulting
        :class:`~px_isaacsim_urdf_importer.contact_sensor_publisher.ContactSensorPublisher`
        nodes are appended to :attr:`contact_sensor_publishers`.

        :param sensor: ``<isaacsim_sensor>`` XML element for this contact sensor.
        :type sensor: xml.etree.ElementTree.Element
        :param sensor_prim_path: Prim path for the sensor.
        :type sensor_prim_path: str
        :param sensor_prim_name: Sensor name used for prim naming and default frame id.
        :type sensor_prim_name: str
        :param sensor_translation: Position offset ``[x, y, z]`` from the parent link.
        :type sensor_translation: list[float]
        :param node_namespace: ROS 2 namespace for publisher nodes.
        :type node_namespace: str
        """
        # Parse optional <parameter> element for physics properties
        frequency = 60.0
        min_threshold = 0.0
        max_threshold = 1e7

        parameter = sensor.find("parameter")
        if parameter is not None:
            if (freq := parameter.get("frequency")) is not None:
                frequency = float(freq)
            if (min_t := parameter.get("threshold_min")) is not None:
                min_threshold = float(min_t)
            if (max_t := parameter.get("threshold_max")) is not None:
                max_threshold = float(max_t)

        contact_sensor = create_contact_sensor(
            prim_path=sensor_prim_path,
            name=sensor_prim_name,
            translation=sensor_translation,
            frequency=frequency,
            min_threshold=min_threshold,
            max_threshold=max_threshold,
        )

        streams = sensor.findall("stream")
        for stream in streams:
            topics = stream.findall("topic")
            for t in topics:
                try:
                    topic_name = t.attrib["name"]
                    msg_type = t.attrib["msg_type"]

                    if (frame_id := t.get("frame_id")) is None:
                        frame_id = sensor_prim_name

                    node = attach_publisher(
                        sensor=contact_sensor,
                        topic_name=topic_name,
                        msg_type=msg_type,
                        frame_id=frame_id,
                        node_namespace=node_namespace,
                        executor=self.executor,
                        frequency=frequency,
                    )
                    if node is not None:
                        self.contact_sensor_publishers.append(node)
                except KeyError:
                    carb.log_warn(
                        f"Cannot create all topics for contact sensor '{sensor_prim_name}'. "
                        "Both attributes 'name' and 'msg_type' need to be specified for every topic."
                    )

    def get_ros2_control_interfaces(self) -> dict[str, dict[str, str | list[str]]]:
        """Extract ``topic_based_ros2_control`` interface info from the URDF.

        Scans all ``<ros2_control>`` elements for
        ``topic_based_ros2_control/TopicBasedSystem`` hardware plugins and
        collects joint-commands topic, joint-states topic and joint names.

        :returns: Dict keyed by ``ros2_control`` name, each value containing
            ``joint_commands_topic``, ``joint_states_topic`` and ``joints``
            keys. Returns ``None`` if no matching interfaces are found.
        :rtype: dict[str, dict[str, str | list[str]]] | None
        """
        urdf_root = ET.parse(self.robot_description).getroot()
        ros2_controls: dict[str, dict[str, str | list[str]]] = {}

        for ros2_control in urdf_root.findall(".//ros2_control"):
            rc_name = ros2_control.attrib[
                "name"
            ]  # Throw error if name attribute missing

            hardware = ros2_control.find("hardware")
            if hardware is None:
                continue  # Skip this ros2_control if hardware is not found

            plugin_element = hardware.find("plugin")
            if (
                plugin_element is None
                or plugin_element.text.strip()
                != "topic_based_ros2_control/TopicBasedSystem"
            ):
                continue  # Skip all hardware that is not topic based

            rc_info: dict[str, str | list] = {}
            for param in hardware.findall("param"):
                name = param.attrib["name"]
                if name == "joint_commands_topic":
                    rc_info["joint_commands_topic"] = (
                        param.text.strip()
                    )  # TODO: Do not allow empty topic name
                elif name == "joint_states_topic":
                    rc_info["joint_states_topic"] = param.text.strip()

            joints: list[str] = []
            for joint in ros2_control.findall("joint"):
                joint_name = joint.attrib["name"]
                joints.append(joint_name)
            rc_info["joints"] = joints

            ros2_controls[rc_name] = rc_info

        return ros2_controls or None
