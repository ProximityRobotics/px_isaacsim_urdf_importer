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


"""ROS 2 publisher attachment helpers for Isaac Sim sensors.

Routes sensor render products to the appropriate ROS 2 bridge writers
(CameraInfo, Image, PointCloud2, LaserScan) and wires up
:class:`~px_isaacsim_urdf_importer.contact_sensor_publisher.ContactSensorPublisher`
nodes for contact sensors.
"""

from __future__ import annotations
from typing import Optional, Union, TYPE_CHECKING
import json
import carb

# import omni.graph.core as og
from omni.syntheticdata import SyntheticData
import omni.syntheticdata._syntheticdata as sd
from isaacsim.sensors.camera import Camera
import omni.replicator.core as rep
from isaacsim.ros2.bridge import read_camera_info

if TYPE_CHECKING:
    from isaacsim.sensors.rtx import LidarRtx
    from isaacsim.sensors.physics import ContactSensor
    from rclpy.executors import MultiThreadedExecutor


def attach_publisher(
    sensor: Union[Camera, LidarRtx, ContactSensor],
    topic_name: str,
    msg_type: str,
    frame_id: str,
    is_depth: bool = False,
    queue_size: int = 30,
    qos_profile: Optional[str] = None,
    node_namespace: str = "",
    draw_pointcloud: bool = False,
    executor: Optional[MultiThreadedExecutor] = None,
    frequency: float = 60.0,
):
    """Attach a ROS 2 publisher to an Isaac Sim sensor.

    Dispatches to the appropriate render-pipeline writer based on *msg_type*
    (``"CameraInfo"``, ``"Image"``, ``"PointCloud2"``, ``"LaserScan"``) or
    creates a :class:`~px_isaacsim_urdf_importer.contact_sensor_publisher.ContactSensorPublisher`
    node for ``"WrenchStamped"``.

    :param sensor: Isaac Sim camera, RTX lidar or contact sensor instance.
    :type sensor: Camera | LidarRtx | ContactSensor
    :param topic_name: ROS 2 topic name (without namespace prefix).
    :type topic_name: str
    :param msg_type: ROS 2 message type string. One of ``"CameraInfo"``,
        ``"Image"``, ``"PointCloud2"``, ``"LaserScan"``, ``"WrenchStamped"``.
    :type msg_type: str
    :param frame_id: TF frame id written into message headers.
    :type frame_id: str
    :param is_depth: Treat the camera stream as a depth image when ``True``.
    :type is_depth: bool
    :param queue_size: Publisher queue depth.
    :type queue_size: int
    :param qos_profile: JSON-serialised QoS profile dict. Defaults to
        ``bestEffort / volatile / keepLast(10)``.
    :type qos_profile: str | None
    :param node_namespace: ROS 2 node namespace prefix.
    :type node_namespace: str
    :param draw_pointcloud: Attach a debug point-cloud visualizer to the
        render product when ``True``.
    :type draw_pointcloud: bool
    :param executor: ROS 2 executor required for ``"WrenchStamped"`` publishers.
    :type executor: rclpy.executors.MultiThreadedExecutor | None
    :param frequency: Sensor publish frequency in Hz (contact sensors only).
    :type frequency: float
    :returns: :class:`~px_isaacsim_urdf_importer.contact_sensor_publisher.ContactSensorPublisher`
        node for ``"WrenchStamped"``, ``None`` otherwise.
    :rtype: ContactSensorPublisher | None
    """
    # Contact sensors use a ROS 2 node publisher, not the render pipeline.
    if msg_type == "WrenchStamped":
        if executor is None:
            carb.log_warn(
                f"Cannot attach contact sensor publisher for topic '{topic_name}': "
                "no executor provided. Pass 'executor' to attach_publisher."
            )
            return
        return _attach_contact_sensor_publisher(
            sensor=sensor,
            topic_name=topic_name,
            frame_id=frame_id,
            node_namespace=node_namespace,
            qos_profile=qos_profile,
            executor=executor,
            frequency=frequency,
        )

    if qos_profile is None:
        qos_profile = json.dumps(
            {
                "createProfile": "Custom",
                "history": "keepLast",
                "depth": 10,
                "reliability": "bestEffort",
                "durability": "volatile",
                "deadline": 0.0,
                "lifespan": 0.0,
                "liveliness": "systemDefault",
                "leaseDuration": 0.0,
            }
        )

    render_product_path = sensor.get_render_product_path()
    namespace_prefix = node_namespace + "/" if node_namespace else node_namespace
    params = {
        "render_product_path": render_product_path,
        "topic_name": topic_name,
        "node_namespace": node_namespace,
        "frame_id": namespace_prefix + frame_id,
        "queue_size": queue_size,
        "qos_profile": qos_profile,
    }

    match msg_type:
        case "CameraInfo":
            _attach_camera_info_publisher(**params)
        case "Image":
            _attach_image_publisher(**params, is_depth=is_depth)
        case "PointCloud2":
            _attach_pointcloud_publisher(**params, is_depth=is_depth)
            if draw_pointcloud:
                _draw_pointcloud(render_product_path)
        case "LaserScan":
            _attach_laserscan_publisher(**params)
            if draw_pointcloud:
                _draw_pointcloud(render_product_path)
        case _:
            carb.log_warn(
                f"Message type '{msg_type}' as defined for topic '{topic_name}' is not supported yet."
            )


def _attach_camera_info_publisher(
    render_product_path: str,
    topic_name: str,
    node_namespace: str,
    frame_id: str,
    queue_size: int,
    qos_profile: str,
):
    writer = rep.writers.get("ROS2PublishCameraInfo")
    camera_info, _ = read_camera_info(render_product_path=render_product_path)
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name,
        qosProfile=qos_profile,
        width=camera_info.width,
        height=camera_info.height,
        projectionType=camera_info.distortion_model,
        k=camera_info.k.reshape([1, 9]),
        r=camera_info.r.reshape([1, 9]),
        p=camera_info.p.reshape([1, 12]),
        physicalDistortionModel=camera_info.distortion_model,
        physicalDistortionCoefficients=camera_info.d,
    )
    writer.attach([render_product_path])

    # step_size = max(1, round(frequency / desired_frequency))
    # gate_path = SyntheticData._get_node_path(
    #     "PostProcessDispatch" + "IsaacSimulationGate", render_product_path
    # )
    # og.Controller.attribute(gate_path + ".inputs:step").set(2)


def _attach_image_publisher(
    render_product_path: str,
    topic_name: str,
    node_namespace: str,
    frame_id: str,
    queue_size: int,
    qos_profile: str,
    is_depth: bool,
):
    if is_depth:
        sensor_type = sd.SensorType.DistanceToImagePlane.name
    else:
        sensor_type = sd.SensorType.Rgb.name

    # step_size = max(1, round(frequency / desired_frequency))

    rv = SyntheticData.convert_sensor_type_to_rendervar(sensor_type)
    writer = rep.writers.get(rv + "ROS2PublishImage")
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name,
        qosProfile=qos_profile,
    )
    writer.attach([render_product_path])

    # gate_path = SyntheticData._get_node_path(
    #     rv + "IsaacSimulationGate", render_product_path
    # )
    # og.Controller.attribute(gate_path + ".inputs:step").set(step_size)


def _draw_pointcloud(render_product_path: str):
    writer = rep.writers.get("RtxLidarDebugDrawPointCloudBuffer")
    writer.attach([render_product_path])


def _attach_pointcloud_publisher(
    render_product_path: str,
    topic_name: str,
    node_namespace: str,
    frame_id: str,
    queue_size: int,
    qos_profile: str,
    is_depth: bool,
):
    # TODO: Why did I do it without buffer for depth camera and with buffer for lidar?
    if is_depth:
        rv = SyntheticData.convert_sensor_type_to_rendervar(
            sd.SensorType.DistanceToImagePlane.name
        )
        writer_name = rv + "ROS2PublishPointCloud"
    else:
        rv = "RtxLidar"
        writer_name = (
            "RtxLidar" + "ROS2PublishPointCloudBuffer"
        )  # TODO: ROS2PublishPointCloud or ROS2PublishPointCloudBuffer? Buffer for "full scan" -> ?
    writer = rep.writers.get(writer_name)
    writer.initialize(
        frameId=frame_id,
        nodeNamespace=node_namespace,
        queueSize=queue_size,
        topicName=topic_name,
        qosProfile=qos_profile,
    )

    writer.attach([render_product_path])


def _attach_laserscan_publisher(
    render_product_path: str,
    topic_name: str,
    node_namespace: str,
    frame_id: str,
    queue_size: int,
    qos_profile: str,
):
    laser_scan_writer = rep.writers.get("RtxLidar" + "ROS2PublishLaserScan")
    laser_scan_writer.initialize(
        topicName=topic_name,
        nodeNamespace=node_namespace,
        frameId=frame_id,
        qosProfile=qos_profile,
        queueSize=queue_size,
    )
    laser_scan_writer.attach([render_product_path])


def _attach_contact_sensor_publisher(
    sensor,
    topic_name: str,
    frame_id: str,
    node_namespace: str,
    qos_profile: Optional[str],
    executor,
    frequency: float,
):
    from px_isaacsim_urdf_importer.contact_sensor_publisher import (
        ContactSensorPublisher,
    )

    node = ContactSensorPublisher(
        prim_path=sensor.prim_path,
        topic_name=topic_name,
        frame_id=frame_id,
        node_namespace=node_namespace,
        frequency=frequency,
        qos_profile=qos_profile,
    )
    executor.add_node(node)
    return node
