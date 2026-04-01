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


"""Isaac Sim RTX lidar sensor factory and configuration helpers.

Provides utilities to build emitter-state arrays from angular grids, validate
and normalize lidar configuration dicts, translate them into USD attribute
kwargs, and finally create an initialized
:class:`~isaacsim.sensors.rtx.LidarRtx` prim.
"""

from __future__ import annotations
import json
import yaml
from pathlib import Path
import numpy as np
import carb
from isaacsim.sensors.rtx import LidarRtx
from pxr import Vt
from isaacsim.core.utils.stage import get_next_free_path
import omni.replicator.core as rep

_SENSOR_META_KEYS = {
    "marketName",
    "modelName",
    "modelVendor",
    "modelVersion",
    "tickRate",
    "encryptionParams"
}
_GENERATION_KEYS = {
    "azimuthMin",
    "azimuthMax",
    "elevationMin",
    "elevationMax",
    "fps",
    "verticalZones",
    "horizontalZones",
    "relativeOutput",
}
_SENSOR_SKIP_KEYS = _SENSOR_META_KEYS | {"emitterStates", "emitterStateCount"} | _GENERATION_KEYS


def _to_vt(value):
    """Convert a Python value to the appropriate USD ``Vt`` array or scalar type.

    :param value: Python ``list``, ``float``, ``int`` or ``str``.
    :type value: list | float | int | str
    :returns: Corresponding ``Vt.FloatArray``, ``Vt.UIntArray``, ``float``,
        ``int`` or ``str``.
    :rtype: Vt.FloatArray | Vt.UIntArray | float | int | str
    """
    if isinstance(value, list):
        if value and isinstance(value[0], float):
            return Vt.FloatArray(value)
        return Vt.UIntArray(value)
    if isinstance(value, float):
        return float(value)
    if isinstance(value, int):
        return int(value)
    return str(value)


def prepare_config(cfg: dict, fps: int) -> dict:
    """Validate and normalize a lidar configuration dict.

    Asserts required fields (``numLines``, ``numRaysPerLine``, ``scanType``),
    resolves ``numberOfEmitters`` / ``numberOfChannels`` consistency, and
    synchronizes scan/report rate fields with *fps* for both
    ``SOLID_STATE`` and ``ROTARY`` scan types.

    :param cfg: Mutable lidar configuration dict (modified in-place).
    :type cfg: dict
    :param fps: Target frames per second used to set scan-rate fields.
    :type fps: int
    :returns: The validated and normalized *cfg* dict.
    :rtype: dict
    :raises AssertionError: On any consistency violation.
    """
    required_fields = ["numLines", "numRaysPerLine", "scanType"]
    for field in required_fields:
        assert field in cfg, f"Missing required field: '{field}'"

    if "emitterStateCount" in cfg:
        assert (
            cfg["emitterStateCount"] == 1
        ), f"This script currently only supports one emitter state, but 'emitterStateCount' is {cfg['emitterStateCount']}."
    else:
        cfg["emitterStateCount"] = 1
    assert isinstance(
        cfg["numRaysPerLine"], list
    ), "Parameter 'numRaysPerLine' is not a list, but should be."
    assert all(
        x == cfg["numRaysPerLine"][0] for x in cfg["numRaysPerLine"]
    ), "All values in 'numRaysPerLine' must be the same for now."
    assert all(
        isinstance(x, int) and x == cfg["numRaysPerLine"][0]
        for x in cfg["numRaysPerLine"]
    ), "All values in 'numRaysPerLine' must be integers."

    has_nr_emitters = "numberOfEmitters" in cfg
    has_nr_channels = "numberOfChannels" in cfg

    if has_nr_emitters and has_nr_channels:
        nr_emitters = cfg["numberOfEmitters"]
        nr_channels = cfg["numberOfChannels"]
        if nr_emitters != nr_channels:
            carb.log_warn(
                f"'numberOfEmitters' ({nr_emitters}) and 'numberOfChannels' ({nr_channels}) conflict. "
                + "Calculating them with 'numLines' and 'numRaysPerLine'[0]"
            )
            cfg["numberOfEmitters"] = cfg["numberOfChannels"] = (
                cfg["numLines"] * cfg["numRaysPerLine"][0]
            )
    elif has_nr_channels:
        carb.log_warn(
            f"Parameter 'numberOfChannels' is not present in the config file. Setting it to the value of "
            + f"'numberOfEmitters' ({cfg['numberOfEmitters']})"
        )
        cfg["numberOfEmitters"] = cfg["numberOfChannels"]
    elif has_nr_emitters:
        carb.log_warn(
            f"Parameter 'numberOfEmitters' is not present in the config file. Setting it to the value of "
            + f"'numberOfChannels' ({cfg['numberOfChannels']})"
        )
        cfg["numberOfChannels"] = cfg["numberOfEmitters"]
    else:
        carb.log_warn(
            "Parameters 'numberOfEmitters' and 'numberOfChannels' are not present in the config file. "
            + "Calculating their values with 'numLines' and 'numRaysPerLine'[0] instead"
        )
        cfg["numberOfEmitters"] = cfg["numberOfChannels"] = (
            cfg["numLines"] * cfg["numRaysPerLine"][0]
        )

    assert cfg["numberOfEmitters"] == cfg["numLines"] * cfg["numRaysPerLine"][0], (
        f"Parameter 'numberOfEmitters' ({cfg['numberOfEmitters']}) does not fit 'numLines' ({cfg['numLines']}) "
        + f"x 'numRaysPerLine'[0] ({cfg['numRaysPerLine'][0]})"
    )

    scan_type = cfg["scanType"]
    assert (
        scan_type == "SOLID_STATE" or scan_type == "ROTARY"
    ), f"Parameter 'scanType' is '{scan_type}' but has to be 'SOLID_STATE' or 'ROTARY'"
    if scan_type == "SOLID_STATE":
        has_report_rate = "reportRateBaseHz" in cfg
        has_scan_rate = "scanRateBaseHz" in cfg
        if has_report_rate and has_scan_rate:
            report_rate = cfg["reportRateBaseHz"]
            scan_rate = cfg["scanRateBaseHz"]
            if report_rate != scan_rate:
                carb.log_warn(
                    f"Parameter 'reportRateBaseHz' ({cfg['reportRateBaseHz']}) and 'scanRateBaseHz' "
                    + f"({cfg['scanRateBaseHz']}) differ. Setting both to given FPS ({fps})"
                )
            elif report_rate != fps:
                carb.log_warn(
                    f"Parameter 'reportRateBaseHz' ({cfg['reportRateBaseHz']}) and 'scanRateBaseHz' "
                    + f"({cfg['scanRateBaseHz']}) differ from given FPS. Setting both to given FPS ({fps})"
                )
            cfg["reportRateBaseHz"] = cfg["scanRateBaseHz"] = fps
        else:
            if has_report_rate:
                if cfg["reportRateBaseHz"] == fps:
                    carb.log_warn(
                        f"Parameter 'scanRateBaseHz' is not present in the config file. Setting it to given FPS ({fps})"
                    )
                else:
                    carb.log_warn(
                        "Parameter 'scanRateBaseHz' is not present in the config file and 'reportRateBaseHz "
                        + f"({cfg['reportRateBaseHz']}) is not the same as given FPS. Setting both to given FPS ({fps})"
                    )
            elif has_scan_rate:
                if cfg["scanRateBaseHz"] == fps:
                    carb.log_warn(
                        f"Parameter 'reportRateBaseHz' is not present in the config file. Setting it to given FPS ({fps})"
                    )
                else:
                    carb.log_warn(
                        "Parameter 'reportRateBaseHz' is not present in the config file and 'scanRateBaseHz "
                        + f"({cfg['scanRateBaseHz']}) is not the same as given FPS. Setting both to given FPS ({fps})"
                    )
            else:
                carb.log_warn(
                    "Parameters 'scanRateBaseHz' and 'reportRateBaseHz' both not present in the config file."
                    + f"Setting both to given FPS ({fps})"
                )
            cfg["scanRateBaseHz"] = cfg["reportRateBaseHz"] = fps
    else:
        if "scanRateBaseHz" in cfg and cfg["scanRateBaseHz"] != fps:
            carb.log_warn(
                f"Parameter 'scanRateBaseHz' ({cfg['scanRateBaseHz']}) is not the same as given FPS ({fps}) "
                + "but should be. Setting the parameter to given FPS."
            )
            cfg["scanRateBaseHz"] = fps
        elif "scanRateBaseHz" not in cfg:
            carb.log_warn(
                f"Parameter scanRateBaseHz is not in the config file. Setting it to given FPS ({fps})"
            )
            cfg["scanRateBaseHz"] = fps

    return cfg


def build_emitter_arrays(
    azimuth_deg: list[float],
    elevation_deg: list[float],
    cfg: dict,
    fps: int = 10,
    num_vertical_zones: int = 3,
    num_horizontal_zones: int = 2,
) -> dict:
    """Build the emitter-state arrays required by the Isaac Sim RTX lidar prim.

    Assigns fire-times by dividing the scan period into
    ``num_vertical_zones x num_horizontal_zones`` zones and sorting emitters
    by zone order.

    :param azimuth_deg: Azimuth angles in degrees for each column of rays.
    :type azimuth_deg: list[float]
    :param elevation_deg: Elevation angles in degrees for each row of rays.
    :type elevation_deg: list[float]
    :param cfg: Validated lidar config dict (passed to :func:`prepare_config`).
    :type cfg: dict
    :param fps: Scan rate in Hz, used to compute per-zone fire times.
    :type fps: int
    :param num_vertical_zones: Number of vertical firing zones.
    :type num_vertical_zones: int
    :param num_horizontal_zones: Number of horizontal firing zones.
    :type num_horizontal_zones: int
    :returns: Dict with emitter-state array keys expected by
        ``omni:sensor:Core:emitterState:s001:<key>`` USD attributes.
    :rtype: dict
    """
    cfg = prepare_config(cfg, fps)

    period_ns = int(1e9 / fps)
    num_zones = num_vertical_zones * num_horizontal_zones
    fire_time_step_ns = period_ns / num_zones

    num_el = cfg["numLines"]
    num_az = cfg["numRaysPerLine"][0]

    records = []
    channel_id = 1
    for el_idx, el in enumerate(elevation_deg):
        v_zone = el_idx * num_vertical_zones // num_el
        for az_idx, az in enumerate(azimuth_deg):
            h_zone = az_idx * num_horizontal_zones // num_az
            zone_idx = v_zone * num_horizontal_zones + h_zone
            fire_time = int(zone_idx * fire_time_step_ns)
            records.append((fire_time, channel_id, az, el))
            channel_id += 1

    records.sort(key=lambda r: r[0])

    return {
        "azimuthDeg": [float(r[2]) for r in records],
        "elevationDeg": [float(r[3]) for r in records],
        "fireTimeNs": [r[0] for r in records],
        "channelId": [int(r[1]) for r in records],
        "distanceCorrectionM": [],
        "focalDistM": [],
        "focalSlope": [],
        "horOffsetM": [],
        "reportRateDiv": [],
        "vertOffsetM": [],
    }


def build_sensor_kwargs(cfg: dict, config_path: Path | str | None = None) -> dict:
    """Translate a lidar config dict into USD attribute kwargs.

    If the config contains generation keys (``azimuthMin``, ``azimuthMax``,
    ``elevationMin``, ``elevationMax``, ``fps``, ``verticalZones``,
    ``horizontalZones``), emitter arrays are generated via
    :func:`build_emitter_arrays` and optionally written to
    ``cfg["relativeOutput"]`` next to *config_path*.

    :param cfg: Lidar configuration dict. Modified in-place when generation
        keys are present.
    :type cfg: dict
    :param config_path: Source config file path, required when
        ``"relativeOutput"`` is set in *cfg*.
    :type config_path: pathlib.Path | str | None
    :returns: Dict of ``"omni:sensor:..."`` USD attribute kwargs ready for
        ``rep.functional.create.omni_lidar``.
    :rtype: dict
    :raises AssertionError: If required fields are missing or emitter state
        is absent after generation.
    """
    if any(k in cfg for k in _GENERATION_KEYS):
        config_path = Path(config_path)

        required = [
            "azimuthMin", "azimuthMax", "elevationMin", "elevationMax",
            "fps", "verticalZones", "horizontalZones"
        ]
        missing = [k for k in required if k not in cfg]
        assert not missing, f"Config has generation keys but is missing: {missing}"

        azimuth_deg = list(np.linspace(cfg["azimuthMin"], cfg["azimuthMax"], cfg["numRaysPerLine"][0]))
        elevation_deg = list(np.linspace(cfg["elevationMin"], cfg["elevationMax"], cfg["numLines"]))

        emitter_state = build_emitter_arrays(
            azimuth_deg,
            elevation_deg,
            cfg,
            fps=cfg["fps"],
            num_vertical_zones=cfg["verticalZones"],
            num_horizontal_zones=cfg["horizontalZones"],
        )
        cfg["emitterStates"] = [emitter_state]

        relative_output = cfg.get("relativeOutput", None)
        if relative_output is not None:
            assert config_path is not None, "config_path must be provided to write output JSON"
            output_path = config_path.parent / relative_output
            output_path.parent.mkdir(parents=True, exist_ok=True)
            output_cfg = {k: v for k, v in cfg.items() if k not in _GENERATION_KEYS}

            if output_path.suffix == ".json":
                with open(output_path, "w") as f:
                    json.dump(output_cfg, f, indent=4)
                carb.log_info(f"Written: {output_path}")
            elif output_path.suffix in (".yaml", ".yml"):
                with open(output_path, "w") as f:
                    yaml.safe_dump(output_cfg, f, default_flow_style=False, allow_unicode=True)
                carb.log_info(f"Written: {output_path}")
            else:
                carb.log_warn(f"Parameter 'relativeOutput' was given, but is not a JSON or YAML file ({relative_output}).")

    assert (
        "emitterStates" in cfg and len(cfg["emitterStates"]) > 0
    ), "Config must contain at least one emitter state (or provide generation keys)"
    kwargs = {}

    for key, value in cfg.items():
        if key in _SENSOR_SKIP_KEYS:
            continue
        kwargs[f"omni:sensor:Core:{key}"] = _to_vt(value)

    for key in _SENSOR_META_KEYS:
        if key in cfg:
            key = "encryption:params" if key == "encryptionParams" else key
            kwargs[f"omni:sensor:{key}"] = str(cfg[key])

    for i, em in enumerate(cfg["emitterStates"]):
        s = f"omni:sensor:Core:emitterState:s{i + 1:03d}:"
        for key, value in em.items():
            kwargs[s + key] = _to_vt(value)

    return kwargs


def create_lidar(
    prim_path: str,
    name: str = "Lidar",
    translation: list[float] | None = None,
    orientation: list[float] | None = None,
    config_path: Path | str | None = None,
) -> LidarRtx:
    """Create and initialize an Isaac Sim RTX lidar prim.

    If *config_path* is provided, the lidar is first created via
    ``rep.functional.create.omni_lidar`` with the full attribute set derived
    from the config file (JSON or YAML). Otherwise the existing prim at
    *prim_path* is wrapped directly.

    :param prim_path: Prim path for the lidar.
    :type prim_path: str
    :param name: Name for the lidar prim.
    :type name: str
    :param translation: Position offset relative to the parent prim ``[x, y, z]``.
    :type translation: list[float] | None
    :param orientation: Orientation quaternion ``[w, x, y, z]``.
    :type orientation: list[float] | None
    :param config_path: Path to a JSON or YAML lidar configuration file.
    :type config_path: pathlib.Path | str | None
    :returns: Initialised :class:`~isaacsim.sensors.rtx.LidarRtx`.
    :rtype: isaacsim.sensors.rtx.LidarRtx
    """
    if config_path is not None:
        config_path = Path(config_path)
        if config_path.suffix == ".json" and config_path.is_file():
            with open(config_path, "r") as config_file:
                config = json.load(config_file)
        elif config_path.suffix in (".yaml", ".yml") and config_path.is_file():
            with open(config_path, "r") as config_file:
                config = yaml.safe_load(config_file)

        kwargs = build_sensor_kwargs(config, config_path)
        prim_path = Path(get_next_free_path(prim_path))
        rep.functional.create.omni_lidar(
            name=str(prim_path.name),
            parent=str(prim_path.parent),
            **kwargs,
        )

    lidar = LidarRtx(
        prim_path=str(prim_path),
        name=name,
        translation=translation,
        orientation=orientation,
    )
    lidar.initialize()
    return lidar
