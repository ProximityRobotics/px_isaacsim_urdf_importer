#
#  Copyright 2026 Proximity Robotics & Automation GmbH
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#        http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.
#


"""ROS 2 node that publishes Isaac Sim contact sensor readings as WrenchStamped."""

from __future__ import annotations
import json

import carb
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSReliabilityPolicy,
    DurabilityPolicy,
)
from geometry_msgs.msg import WrenchStamped

from isaacsim.sensors.physics import _sensor


class ContactSensorPublisher(Node):
    """ROS 2 node that reads an Isaac Sim ContactSensor prim and publishes
    the contact force as a geometry_msgs/WrenchStamped message.

    The force value reported by the ContactSensor interface is placed in
    `wrench.force.z`. All other wrench components remain zero.

    Example URDF sensor tag::

        <sensor name="my_contact_sensor" type="contact">
            <parent link="contact_sensor_fl1" />
            <parameter frequency="60" threshold_min="0" threshold_max="10000000" />
            <stream type="force">
                <topic name="contact/fl1" msg_type="WrenchStamped" />
            </stream>
        </sensor>
    """

    def __init__(
        self,
        prim_path: str,
        topic_name: str,
        frame_id: str,
        node_namespace: str = "",
        frequency: float = 60.0,
        qos_profile: str | None = None,
    ):
        """Initialise the contact sensor publisher node.

        :param prim_path: USD prim path of the Isaac Sim contact sensor.
        :type prim_path: str
        :param topic_name: ROS 2 topic on which to publish.
        :type topic_name: str
        :param frame_id: TF frame id written into message headers.
        :type frame_id: str
        :param node_namespace: ROS 2 node namespace.
        :type node_namespace: str
        :param frequency: Publish frequency in Hz.
        :type frequency: float
        :param qos_profile: JSON-serialised QoS profile dict. Falls back to
            ``BEST_EFFORT / VOLATILE / keepLast(10)`` on parse errors or
            when ``None``.
        :type qos_profile: str | None
        """
        node_name = "contact_sensor_publisher_" + prim_path.replace("/", "_").strip("_")
        node_namespace = "" if node_namespace is None else node_namespace
        super().__init__(node_name, namespace=node_namespace)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        qos = self._build_qos(qos_profile)

        namespace_prefix = node_namespace + "/" if node_namespace else node_namespace

        self._prim_path = prim_path
        self._frame_id = namespace_prefix + frame_id

        self._contact_sensor_interface = _sensor.acquire_contact_sensor_interface()

        self._publisher = self.create_publisher(WrenchStamped, topic_name, qos)
        self._timer = self.create_timer(1.0 / frequency, self._on_timer)

    @staticmethod
    def _build_qos(qos_profile: str | None) -> QoSProfile:
        """Parse a JSON QoS string into a :class:`~rclpy.qos.QoSProfile`.

        :param qos_profile: JSON-serialised QoS dict, or ``None``.
        :type qos_profile: str | None
        :returns: Parsed :class:`~rclpy.qos.QoSProfile`, or the default
            ``BEST_EFFORT / VOLATILE / keepLast(10)`` profile on failure.
        :rtype: rclpy.qos.QoSProfile
        """
        if qos_profile is not None:
            try:
                qos_dict = json.loads(qos_profile)
                reliability_str = qos_dict.get("reliability", "reliable")
                reliability = (
                    QoSReliabilityPolicy.RELIABLE
                    if reliability_str == "reliable"
                    else QoSReliabilityPolicy.BEST_EFFORT
                )
                return QoSProfile(
                    depth=qos_dict.get("depth", 10),
                    history=QoSHistoryPolicy.KEEP_LAST,
                    reliability=reliability,
                )
            except Exception as exc:
                carb.log_warn(
                    f"[ContactSensorPublisher] Could not parse qos_profile, using defaults: {exc}"
                )
        return QoSProfile(
            depth=10,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

    def _on_timer(self):
        """Read the contact sensor and publish a :class:`geometry_msgs.msg.WrenchStamped` message.

        The contact force value is written to ``wrench.force.z``; all other
        wrench components remain zero.
        """
        try:
            # TODO: Check if force xyz components can be with contact position/normal
            # contact_sensor.add_raw_contact_data_to_frame()
            # contact_sensor.get_current_frame()
            reading = self._contact_sensor_interface.get_sensor_reading(
                self._prim_path,
                use_latest_data=True,
            )
        except Exception as exc:
            carb.log_warn(
                f"[ContactSensorPublisher] Failed to read '{self._prim_path}': {exc}"
            )
            return

        msg = WrenchStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._frame_id
        msg.wrench.force.z = float(reading.value)
        self._publisher.publish(msg)
