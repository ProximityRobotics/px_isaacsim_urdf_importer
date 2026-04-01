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


"""ROS 2 launch file for the pxIsaacSimURDFImporter.

Reads a YAML config file (default ``config/config.yaml``), resolves all
package-relative paths, and launches Isaac Sim via the ``python.sh`` entry
point with the configured robots, scene and robot-interface class.
"""

import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.logging import get_logger

from ament_index_python.packages import get_package_share_directory


logger = get_logger(__name__)


# Default values:
#   No robot description file -> no robot will be imported
#   No scene file -> empty scene with ground plane and light will be created
#   Use px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface as simulation robot interface
#   Use px_isaacsim_urdf_importer/scripts/run_simulation.py as run script


DEFAULT_PATHS = {
    "sim_robot_interface": {
        "class_path": "px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface",
    },
    "run_script": {
        "package_or_path": "px_isaacsim_urdf_importer",
        "relative_file": "scripts/run_simulation.py",
    },
}


def resolve_path(package_or_path: str, relative_file: str) -> str:
    """Resolve a ROS 2 package name or absolute/HTTP path to a full file path.

    :param package_or_path: ROS 2 package name, absolute directory path, or
        HTTP URL.
    :type package_or_path: str
    :param relative_file: File path relative to the package share or directory.
    :type relative_file: str
    :returns: Absolute file path.
    :rtype: str
    :raises RuntimeError: If ``package_or_path`` is neither a known package nor
        an absolute/HTTP path.
    """
    if os.path.isabs(package_or_path) or package_or_path.startswith("http"):
        return os.path.join(package_or_path, relative_file)

    try:
        package_path = get_package_share_directory(package_or_path)
        return os.path.join(package_path, relative_file)
    except Exception:
        raise RuntimeError(
            "Could not resolve path for package or path "
            + f"'{package_or_path}' (not a package and not absolute or http)"
        )
    

def resolve_cfg_entry(entry: dict) -> str | dict:
    """Resolve a single YAML config entry to its final value.

    Entries with ``package_or_path`` + ``relative_file`` keys are resolved to
    an absolute path via :func:`resolve_path`. Entries with a ``class_path``
    key return the class path string directly. All other entries are returned
    unchanged.

    :param entry: Config dict entry from the YAML file.
    :type entry: dict
    :returns: Resolved string value or the original dict.
    :rtype: str | dict
    """
    if "package_or_path" in entry and "relative_file" in entry:
        return resolve_path(entry["package_or_path"], entry["relative_file"])
    
    if "class_path" in entry:
        return entry["class_path"]
    
    return entry

def resolve_robots_cfg_entry(robots: list[dict]) -> list[dict]:
    """Resolve the ``robots`` list from the YAML config.

    Each entry must contain ``package_or_path`` and ``relative_file`` keys
    which are resolved to an absolute ``path`` key (the originals are removed).

    :param robots: List of robot config dicts.
    :type robots: list[dict]
    :returns: List with each entry's path resolved to an absolute file path.
    :rtype: list[dict]
    """
    resolved_robots = []
    for entry in robots:
        entry["path"] = resolve_path(entry["package_or_path"], entry["relative_file"])
        del entry["package_or_path"]
        del entry["relative_file"]
        resolved_robots.append(entry)
    return resolved_robots

def load_config(context, *args, **kwargs) -> dict:
    """Load and resolve the simulation configuration from the YAML file.

    Falls back to ``config/default_config.yaml`` (creating it if absent) when
    the configured path does not exist. All path entries are resolved to
    absolute paths and missing keys are filled with :data:`DEFAULT_PATHS`.

    :param context: ROS 2 launch context (provides ``config_file`` substitution).
    :type context: launch.launch_context.LaunchContext
    :returns: Fully resolved configuration dict.
    :rtype: dict
    """
    cfg_file = LaunchConfiguration("config_file").perform(context)
    default_cfg_file = os.path.join(
        get_package_share_directory("px_isaacsim_urdf_importer"),
        "config",
        "default_config.yaml",
    )

    if os.path.exists(cfg_file):
        with open(cfg_file, "r") as f:
            yaml_cfg = yaml.safe_load(f) or {}
        logger.info(f"Loaded configuration from '{cfg_file}'")
    else:
        if os.path.exists(default_cfg_file):
            with open(default_cfg_file, "r") as f:
                yaml_cfg = yaml.safe_load(f) or {}
            logger.warn(
                f"Configuration file '{cfg_file}' not found, "
                + f"loaded default configuration from '{default_cfg_file}'"
            )
        else:
            with open(default_cfg_file, "w") as f:
                yaml.dump(DEFAULT_PATHS, f, default_flow_style=False)
            logger.warn(
                f"Configuration file '{cfg_file}' not found, "
                + f"created default configuration at '{default_cfg_file}'"
            )
            yaml_cfg = DEFAULT_PATHS.copy()

    for key, value in yaml_cfg.items():
        if key == "robots" and isinstance(value, list):
            yaml_cfg[key] = resolve_robots_cfg_entry(value)
        else:
            yaml_cfg[key] = resolve_cfg_entry(value)
        logger.info(f"Resolved path for '{key}': {yaml_cfg[key]}")

    for key, default_entry in DEFAULT_PATHS.items():
        if key not in yaml_cfg:
            yaml_cfg[key] = resolve_cfg_entry(default_entry)
            logger.info(f"Resolved path for '{key}': {yaml_cfg[key]}")

    return yaml_cfg


def generate_launch_description():
    """Generate the ROS 2 :class:`~launch.LaunchDescription`.

    Declares the ``config_file`` launch argument and uses two
    :class:`~launch.actions.OpaqueFunction` steps — one to load and resolve
    the YAML config, and one to build and return the Isaac Sim
    :class:`~launch.actions.ExecuteProcess` action.

    :returns: :class:`~launch.LaunchDescription` with all actions.
    :rtype: launch.LaunchDescription
    """
    # TODO: allow robot description, scne description, sim robot interface, 
    #  and run script as launch args as well? (priority over config)
    declare_config_file_cmd = DeclareLaunchArgument(
        "config_file",
        default_value=os.path.join(
            get_package_share_directory("px_isaacsim_urdf_importer"),
            "config",
            "config.yaml",
        ),
        description="Path to YAML configuration file for the PX Isaac Sim URDF Importer launch.",
    )

    loaded_config = {}

    def store_config(context, *args, **kwargs):
        loaded_config["data"] = load_config(context, *args, **kwargs)
        return []
    
    def run_sim(context, *args, **kwargs):
        python_sh = os.path.join(
            os.path.expanduser("~"),
            "isaacsim",
            "_build",
            "linux-x86_64",
            "release",
            "python.sh",
        )
        config = loaded_config["data"]

        cmd = [
            python_sh,
            config["run_script"],
            "--robots",
            str(config.get("robots", "")),
            "--scene-description",
            config.get("scene", ""),
            "--sim-robot-interface",
            config["sim_robot_interface"],
            "--app-config",
            str(config.get("app", "{}"))
        ]

        return [ExecuteProcess(cmd=cmd, output="screen")]

    return LaunchDescription(
        [
            declare_config_file_cmd,
            OpaqueFunction(function=store_config),
            OpaqueFunction(function=run_sim),
        ]
    )
