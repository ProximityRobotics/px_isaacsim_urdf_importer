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


"""Isaac Sim contact sensor factory.

Provides :func:`create_contact_sensor` to instantiate and initialize an
Isaac Sim :class:`~isaacsim.sensors.physics.ContactSensor` prim.
"""

from __future__ import annotations
from typing import Optional

from isaacsim.sensors.physics import ContactSensor


def create_contact_sensor(
    prim_path: str,
    name: str,
    translation: Optional[list[float]] = None,
    frequency: float = 60.0,
    min_threshold: float = 0.0,
    max_threshold: float = 1e7,
) -> ContactSensor:
    """Create and initialize an Isaac Sim contact sensor prim.

    The sensor is created with ``radius=-1`` (full-body contact detection).

    :param prim_path: Prim path at which the sensor is created.
    :type prim_path: str
    :param name: Name for the sensor prim.
    :type name: str
    :param translation: Position offset relative to the parent prim ``[x, y, z]``.
    :type translation: list[float] | None
    :param frequency: Sensor update frequency in Hz.
    :type frequency: float
    :param min_threshold: Minimum contact force threshold in N.
    :type min_threshold: float
    :param max_threshold: Maximum contact force threshold in N.
    :type max_threshold: float
    :returns: Initialised :class:`~isaacsim.sensors.physics.ContactSensor`.
    :rtype: isaacsim.sensors.physics.ContactSensor
    """
    sensor = ContactSensor(
        prim_path=prim_path,
        name=name,
        frequency=frequency,
        translation=translation,
        min_threshold=min_threshold,
        max_threshold=max_threshold,
        radius=-1,
    )
    sensor.initialize()
    return sensor
