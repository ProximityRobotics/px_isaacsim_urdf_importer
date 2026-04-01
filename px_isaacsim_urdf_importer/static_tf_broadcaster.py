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

"""ROS 2 node that continuously re-publishes a fixed TF transform.

Subscribes to ``/clock`` and broadcasts the same static transform on every
tick.
"""

from __future__ import annotations
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import Quaternion, Vector3, TransformStamped
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    DurabilityPolicy,
)


class StaticfTfBroadcaster(Node):
    """ROS 2 node that broadcasts a fixed transform on every simulation clock tick."""

    def __init__(
        self,
        node_name: str,
        child_frame_id: str,
        frame_id: str = "world",
        namespace: str | None = None,
        position: list[float] | None = None,
        orientation: list[float] | None = None,
    ):
        """Initialize the broadcaster node and create the clock subscription.

        :param node_name: ROS 2 node name.
        :type node_name: str
        :param child_frame_id: TF child frame id (e.g. ``"odom"``).
        :type child_frame_id: str
        :param frame_id: TF parent frame id. Defaults to ``"world"``.
        :type frame_id: str
        :param namespace: ROS 2 node namespace. ``None`` maps to an empty
            string (no namespace).
        :type namespace: str | None
        :param position: Translation ``[x, y, z]`` in meters. Defaults to the
            origin when ``None``.
        :type position: list[float] | None
        :param orientation: Rotation quaternion ``[w, x, y, z]``. Defaults to
            the identity quaternion when ``None``.
        :type orientation: list[float] | None
        """
        namespace = namespace if namespace is not None else ""
        super().__init__(
            node_name,
            namespace=namespace,
        )
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        namespace_prefix = namespace + "/" if namespace else namespace

        self.child_frame_id = namespace_prefix + child_frame_id
        self.frame_id = namespace_prefix + frame_id
        self.position = position if position is not None else [0.0, 0.0, 0.0]
        self.orientation = (
            orientation if orientation is not None else [1.0, 0.0, 0.0, 0.0]
        )

        self.clock_sub = self.create_subscription(
            Clock, "/clock", self.clock_callback, qos_profile=qos
        )
        self.tf_broadcaster = TransformBroadcaster(self)

    def clock_callback(self, msg: Clock) -> None:
        """Build and send the fixed transform stamped with the current simulation time.

        :param msg: Incoming clock message providing the simulation timestamp.
        :type msg: rosgraph_msgs.msg.Clock
        """
        t = TransformStamped()
        t.header.stamp = msg.clock
        t.header.frame_id = self.frame_id
        t.child_frame_id = self.child_frame_id

        t.transform.translation = Vector3(
            x=float(self.position[0]),
            y=float(self.position[1]),
            z=float(self.position[2]),
        )
        t.transform.rotation = Quaternion(
            w=float(self.orientation[0]),
            x=float(self.orientation[1]),
            y=float(self.orientation[2]),
            z=float(self.orientation[3]),
        )

        self.tf_broadcaster.sendTransform(t)
