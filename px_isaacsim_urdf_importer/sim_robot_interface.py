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


"""ROS 2 node that bridges Isaac Sim articulation joint states and commands.

Subscribes to ``/clock`` to stay synchronised with simulation time, publishes
joint states, and forwards joint-command messages to the Isaac Sim
articulation via ``topic_based_ros2_control``.
"""

from __future__ import annotations
import carb

import numpy as np
from scipy.spatial.transform import Rotation

from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
    DurabilityPolicy,
)
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Quaternion, Vector3, TransformStamped
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from tf2_ros import TransformBroadcaster

from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.core.api import World


class SimRobotInterface(Node):
    """ROS 2 node bridging an Isaac Sim articulation to ``topic_based_ros2_control``.

    Subscribes to ``/clock`` for simulation-time synchronisation, publishes
    joint states on each clock tick, forwards incoming joint-command messages
    to the articulation, and optionally publishes odometry.
    """

    def __init__(
        self,
        robot: SingleArticulation,
        world: World,
        ros2_control_info: dict[str, dict[str, str]] | None = None,
        publish_odometry: bool = False,
        namespace: str | None = None,
    ):
        """Initialise the robot-interface node.

        :param robot: Isaac Sim articulation to interface with.
        :type robot: isaacsim.core.prims.SingleArticulation
        :param world: Active :class:`~isaacsim.core.api.World` instance.
        :type world: isaacsim.core.api.World
        :param ros2_control_info: Dict of ``ros2_control`` interface descriptions
            as returned by
            :meth:`~urdf_importer.PxIsaacSimUrdfImporter.get_ros2_control_interfaces`.
            Falls back to a single default interface on ``joint_states`` /
            ``joint_commands`` topics when ``None``.
        :type ros2_control_info: dict[str, dict[str, str]] | None
        :param publish_odometry: Publish ``nav_msgs/Odometry`` and broadcast
            the odom → robot TF when ``True``.
        :type publish_odometry: bool
        :param namespace: ROS 2 node namespace. Defaults to the robot name
            (lower-cased).
        :type namespace: str | None
        """
        namespace = namespace if namespace is not None else robot.name.lower()
        super().__init__(
            f"sim_robot_interface_node",
            namespace=namespace,
        )
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.namespace_prefix = namespace + "/" if namespace else namespace

        self.robot = robot
        joints = list(self.robot.dof_names)
        self._joint_name_to_index = {name: i for i, name in enumerate(joints)}
        self.world = world
        self.publish_odometry = publish_odometry

        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.clock_subscription = self.create_subscription(
            Clock, "/clock", self.clock_callback, qos
        )

        # TODO: Get this functionality in general so you do not need to implement it in your own SimRobotInterface node
        self.ros2_control_info = self.get_extended_ros2_control_info(
            ros2_control_info=ros2_control_info, joints=joints
        )

        if self.publish_odometry:
            qos.depth = 10
            # TODO: Implement and test odometry
            self.odometry_publisher = self.create_publisher(
                Odometry, "odom", qos_profile=qos
            )
            self.odometry_transform_broadcaster = TransformBroadcaster(self)

    def clock_callback(self, msg):
        """Publish joint states (and optionally odometry) on each clock tick.

        No-ops when the simulation is not playing.

        :param msg: Incoming :class:`rosgraph_msgs.msg.Clock` message.
        :type msg: rosgraph_msgs.msg.Clock
        """
        if not self.world.is_playing():
            return

        stamp = msg.clock

        try:  # Sometimes get_joint_positions etc. return None instead of list / np.array
            # Publish joint states
            positions = self.robot.get_joint_positions().tolist()
            velocities = self.robot.get_joint_velocities().tolist()
            efforts = self.robot.get_measured_joint_efforts().tolist()

            for data in self.ros2_control_info.values():
                indices = data["indices"]
                joint_states_msg = data["joint_states_msg"]
                joint_states_msg.header.stamp = stamp
                joint_states_msg.position = [positions[i] for i in indices]
                joint_states_msg.velocity = [velocities[i] for i in indices]
                joint_states_msg.effort = [efforts[i] for i in indices]

                data["joint_states_publisher"].publish(joint_states_msg)

            if self.publish_odometry:
                odom_msg, position, orientation_ros = self.create_odometry_message(
                    stamp=stamp
                )
                self.odometry_publisher.publish(odom_msg)
                self.publish_odometry_tf(
                    stamp=stamp, position=position, orientation_ros=orientation_ros
                )

        except AttributeError as e:
            carb.log_error(f"Unable to get joint states: {e}")

    def create_odometry_message(self, stamp: Time) -> Odometry:
        """Build a ``nav_msgs/Odometry`` message from the robot's current pose and velocity.

        Pose and twist covariances are fixed diagonal matrices suited for 2-D
        navigation (large values for unused DOFs).

        :param stamp: Simulation timestamp for the message header.
        :type stamp: builtin_interfaces.msg.Time
        :returns: Tuple of ``(odom_msg, position, orientation_ros)`` where
            *position* is ``[x, y, z]`` and *orientation_ros* is ``[x, y, z, w]``.
        :rtype: tuple[nav_msgs.msg.Odometry, list[float], list[float]]
        """
        # Create message base
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = self.namespace_prefix + "odom"
        odom_msg.child_frame_id = (
            self.namespace_prefix + self.robot.prim_path.split("/")[-1]
        )

        # TODO If articulation root is moved, e.g. to the robot parent prim path
        # instead of base_link (usually), get_local_pose might not work as
        # expected here
        position, orientation = self.robot.get_local_pose()
        position = list(map(float, position))
        w, x, y, z = orientation
        orientation_ros = list(map(float, [x, y, z, w]))

        # TODO add parameter for covariance
        # Current covariance for 2D case (large values for z, roll, pitch to downweight unused DOFs)
        odom_msg.pose.covariance = np.diag(
            [1e-6, 1e-6, 1e6, 1e6, 1e6, 1e-6]
        ).flatten()  # x, y, z, roll, pitch, yaw
        odom_msg.twist.covariance = np.diag([1e-6, 1e-6, 1e6, 1e6, 1e6, 1e-6]).flatten()

        # Set pose
        odom_msg.pose.pose.position = Point(x=position[0], y=position[1], z=position[2])
        odom_msg.pose.pose.orientation = Quaternion(
            **dict(zip(["x", "y", "z", "w"], orientation_ros))
        )

        # Set twist
        angular_velocity = self.robot.get_angular_velocity()
        linear_velocity = self.robot.get_linear_velocity()

        rot = Rotation.from_quat(orientation_ros)
        lin_vel_body = rot.inv().apply(
            linear_velocity
        )  # Convert from world frame to robot body frame (child_frame_id)
        ang_vel_body = rot.inv().apply(angular_velocity)

        odom_msg.twist.twist.linear = Vector3(
            x=lin_vel_body[0], y=lin_vel_body[1], z=lin_vel_body[2]
        )
        odom_msg.twist.twist.angular = Vector3(
            x=ang_vel_body[0], y=ang_vel_body[1], z=ang_vel_body[2]
        )

        return odom_msg, position, orientation_ros

    def publish_odometry_tf(
        self, stamp: Time, position: list[float], orientation_ros: list[float]
    ):
        """Broadcast the ``odom`` → robot TF transform with robot TF frame usually being ``base_link``.

        :param stamp: Simulation timestamp for the transform header.
        :type stamp: builtin_interfaces.msg.Time
        :param position: Robot position ``[x, y, z]`` in the odom frame.
        :type position: list[float]
        :param orientation_ros: Robot orientation ``[x, y, z, w]`` in the odom frame.
        :type orientation_ros: list[float]
        """
        # Create message base
        odom_tf_msg = TransformStamped()
        odom_tf_msg.header.stamp = stamp
        odom_tf_msg.header.frame_id = self.namespace_prefix + "odom"
        odom_tf_msg.child_frame_id = self.namespace_prefix + self.robot.prim_path.split("/")[-1]

        # Set pose
        odom_tf_msg.transform.translation = Vector3(
            x=position[0], y=position[1], z=position[2]
        )
        odom_tf_msg.transform.rotation = Quaternion(
            **dict(zip(["x", "y", "z", "w"], orientation_ros))
        )

        self.odometry_transform_broadcaster.sendTransform(odom_tf_msg)

    def get_extended_ros2_control_info(
        self, ros2_control_info: dict[str, dict[str, str]] | None, joints: list[str]
    ) -> dict:
        """Extend the ros2_control info dict with live ROS 2 pub/sub objects.

        Adds ``joint_commands_subscriber``, ``joint_states_publisher``,
        ``indices`` (DOF index list) and ``joint_states_msg`` to each entry.
        When *ros2_control_info* is ``None``, a single default interface on
        ``joint_states`` / ``joint_commands`` covering all joints is created.

        :param ros2_control_info: Raw interface dict from
            :meth:`~urdf_importer.PxIsaacSimUrdfImporter.get_ros2_control_interfaces`,
            or ``None``.
        :type ros2_control_info: dict[str, dict[str, str]] | None
        :param joints: Ordered list of all robot DOF names.
        :type joints: list[str]
        :returns: Extended dict keyed by interface name.
        :rtype: dict
        """
        if ros2_control_info is not None:
            extended_ros2_control_info = ros2_control_info.copy()
            for info_name, info in ros2_control_info.items():
                joint_names = info["joints"]

                extended_ros2_control_info[info_name]["joint_commands_subscriber"] = (
                    self.create_subscription(
                        JointState,
                        info["joint_commands_topic"],
                        self.create_joint_commands_callback(joint_names=joint_names),
                        10,
                    )
                )

                extended_ros2_control_info[info_name]["joint_states_publisher"] = (
                    self.create_publisher(JointState, info["joint_states_topic"], 10)
                )

                extended_ros2_control_info[info_name]["indices"] = [
                    self._joint_name_to_index[joint_name] for joint_name in joint_names
                ]

                extended_ros2_control_info[info_name]["joint_states_msg"] = JointState(
                    name=joint_names
                )
        else:
            ros2_control_info = {
                "joint_states_topic": "joint_states",
                "joint_states_publisher": self.create_publisher(
                    JointState, "joint_states", 10
                ),
                "joint_commands_topic": "joint_commands",
                "joint_commands_subscriber": self.create_subscription(
                    JointState,
                    "joint_commands",
                    self.create_joint_commands_callback(joint_names=joints),
                    10,
                ),
                "joints": joints,
                "indices": [
                    self._joint_name_to_index[joint_name] for joint_name in joints
                ],
                "joint_states_msg": JointState(name=joints),
            }
            extended_ros2_control_info = {self.robot.name.lower(): ros2_control_info}
        return extended_ros2_control_info

    def create_joint_commands_callback(self, joint_names: list[str]) -> callable:
        """Return a subscription callback that applies joint commands to the articulation.

        The callback validates incoming joint names, then builds an
        :class:`~isaacsim.core.utils.types.ArticulationAction` from the
        non-empty fields (position, velocity, effort) and applies it.

        :param joint_names: Authoritative list of joint names for this interface.
        :type joint_names: list[str]
        :returns: Callback function for a ``sensor_msgs/JointState`` subscription.
        :rtype: callable
        """

        def joint_commands_callback(msg):
            if not all(joint_name in joint_names for joint_name in msg.name):
                self.get_logger().warning(
                    f"Joint names {msg.name} in message do not match "
                    + f"joint names {joint_names}."
                )
                return

            if not self.world.is_playing():
                return

            position_joint_indices = []
            joint_positions_new = []
            joint_velocities_new = []
            joint_efforts_new = []

            for idx, name in enumerate(msg.name):
                dof_index = self.robot.get_dof_index(name)
                position_joint_indices.append(dof_index)

                joint_positions_new.append(msg.position[idx] if msg.position else None)
                joint_velocities_new.append(msg.velocity[idx] if msg.velocity else None)
                joint_efforts_new.append(msg.effort[idx] if msg.effort else None)

                def none_if_all_none(lst):
                    return None if all(x is None for x in lst) else lst

                # TODO Avoid PhysX error:
                # "In your case: self._dc.set_articulation_dof_efforts(art, dof_efforts) in the _on_physics_step method.
                #  Tips: set the art and dof_efforts as class properties, modify them in the ROS subscriber callback
                #  and use them in the _on_physics_step method.""

                action = ArticulationAction(
                    joint_positions=none_if_all_none(joint_positions_new),
                    joint_velocities=none_if_all_none(joint_velocities_new),
                    joint_efforts=none_if_all_none(joint_efforts_new),
                    joint_indices=position_joint_indices,
                )
                self.robot.apply_action(action)

        return joint_commands_callback
