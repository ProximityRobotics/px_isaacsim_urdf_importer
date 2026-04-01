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


"""Isaac Sim camera sensor factory.

Provides :func:`create_camera` to instantiate and configure an Isaac Sim
:class:`~isaacsim.sensors.camera.Camera` prim from a configuration dict.
"""

from __future__ import annotations
from typing import Optional
import carb

from isaacsim.sensors.camera import Camera

def create_camera(
        prim_path: str,
        name: str = "Camera",
        translation: Optional[list[float]] = None,
        orientation: Optional[list[float]] = None,
        config: Optional[dict] = None,
    ) -> Camera:
    """Create and initialize an Isaac Sim camera prim.

    Applies optional configuration values (focal length, aperture, resolution,
    clipping range, shutter and distortion model) from *config* after
    initialization.

    :param prim_path: Prim path at which the camera is created.
    :type prim_path: str
    :param name: Name for the camera prim.
    :type name: str
    :param translation: Position offset relative to the parent prim ``[x, y, z]``.
    :type translation: list[float] | None
    :param orientation: Orientation quaternion ``[w, x, y, z]``.
    :type orientation: list[float] | None
    :param config: Dict of camera parameters. Supported keys: ``dt``,
        ``frequency``, ``focal_length``, ``focus_distance``, ``f_stop``,
        ``projection_mode``, ``stereo_role``, ``horizontal_aperture``,
        ``vertical_aperture``, ``resolution``, ``clipping_range``,
        ``shutter_properties``, ``distortion_model``.
    :type config: dict | None
    :returns: Initialized :class:`~isaacsim.sensors.camera.Camera`.
    :rtype: isaacsim.sensors.camera.Camera
    """
    # TODO: publish tf for camera frame if not part of urdf
    camera = Camera(
        prim_path=prim_path,
        name=name,
        translation=translation,
        orientation=orientation,
    )
    camera.initialize()

    if config is not None:
        SETTERS = {
            "dt": camera.set_dt,
            "frequency": camera.set_frequency,
            "focal_length": camera.set_focal_length,
            "focus_distance": camera.set_focus_distance,
            "f_stop": camera.set_lens_aperture,
            "projection_mode": camera.set_projection_mode,
            "stereo_role": camera.set_stereo_role,
        }
        for key, setter in SETTERS.items():
            if (value := config.get(key)) is not None:
                setter(value)

        # Set aperture
        # --> If only horizontal or vertical is defined, make pixels square, else use defined values separately
        # TODO: ROS 2 bridge camera info automatically sets fy to fx "as the renderer assumes square pixels"
        horizontal_aperture = config.get("horizontal_aperture")
        vertical_aperture = config.get("vertical_aperture")
        maintain_square_pixels = not (
            horizontal_aperture is not None and vertical_aperture is not None
        )
        if horizontal_aperture is not None:
            camera.set_horizontal_aperture(
                horizontal_aperture,
                maintain_square_pixels=maintain_square_pixels,
            )
        if vertical_aperture is not None:
            camera.set_vertical_aperture(
                vertical_aperture,
                maintain_square_pixels=maintain_square_pixels,
            )

        # Set resolution
        if (resolution := config.get("resolution")) is not None:
            camera.set_resolution(
                resolution,
                maintain_square_pixels=maintain_square_pixels,
            )

        # Set clipping range
        if (clipping_range := config.get("clipping_range")) is not None:
            camera.set_clipping_range(
                near_distance=clipping_range[0], far_distance=clipping_range[1]
            )

        # Set shutter properties
        if (shutter_properties := config.get("shutter_properties")) is not None:
            camera.set_shutter_properties(
                delay_open=shutter_properties[0], delay_close=shutter_properties[1]
            )

        # Set distortion
        if (distortion_model := config.get("distortion_model")) is not None:
            if (distortion_type := distortion_model.pop("name")) is not None:
                if distortion_type == "pinhole":
                    camera.set_lens_distortion_model(distortion_type)
                elif distortion_model == "ftheta":
                    camera.set_ftheta_properties(**distortion_model)
                elif distortion_model == "kannala_brandt_k3":
                    camera.set_kannala_brandt_k3_properties(**distortion_model)
                elif distortion_model == "rad_tan_thin_prism":
                    camera.set_rad_tan_thin_prism_properties(**distortion_model)
                elif distortion_model == "lut":
                    camera.set_lut_properties(**distortion_model)
                elif distortion_model == "opencv_pinhole":
                    camera.set_opencv_pinhole_properties(**distortion_model)
                elif distortion_model == "opencv_fisheye":
                    camera.set_opencv_fisheye_properties(**distortion_model)
            else:
                carb.log_warn(
                    f"A name is required to set the distortion model for camera '{name}'."
                )

    return camera