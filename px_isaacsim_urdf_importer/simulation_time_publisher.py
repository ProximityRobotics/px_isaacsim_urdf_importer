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


"""ROS 2 node that publishes Isaac Sim simulation time on ``/clock``."""

from __future__ import annotations

import math

from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, DurabilityPolicy

from isaacsim.core.api import World


class SimulationTimePublisher(Node):
    """ROS 2 node that publishes Isaac Sim wall-clock time on the ``/clock`` topic.

    Uses a ``BEST_EFFORT / VOLATILE`` QoS profile.
    """

    def __init__(self, world: World, timer_period: float = 0.1):
        """Initialize the node and start the publish timer.

        :param world: Isaac Sim :class:`~isaacsim.core.api.World` instance
            whose :attr:`current_time` is published.
        :type world: isaacsim.core.api.World
        :param timer_period: Publish interval in seconds.
        :type timer_period: float
        """
        super().__init__("simulation_time_publisher")

        qos = QoSProfile(
            depth=1,
            history=QoSHistoryPolicy.KEEP_LAST,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.world = world
        self.clock_pub = self.create_publisher(Clock, "/clock", qos_profile=qos)

        self.timer = self.create_timer(timer_period, self.timer_callback)

    def timer_callback(self):
        """Read current simulation time and publish a :class:`rosgraph_msgs.msg.Clock` message."""
        sim_time = self.world.current_time

        frac, whole = math.modf(sim_time)

        clock_msg = Clock()
        clock_msg.clock = Time(sec=int(whole), nanosec=int(frac * 1e9))

        self.clock_pub.publish(clock_msg)
