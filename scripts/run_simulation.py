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


"""Entry point for the Isaac Sim URDF importer simulation.

Parses CLI arguments, initialises :class:`~simulation.Simulation`, imports
all requested robots, sets up ROS 2 robot-interface nodes and runs the main
simulation loop.
"""

import argparse
import ast


parser = argparse.ArgumentParser(
    description="Run Isaac Sim simulation with a specific scene and import a robot.",
    add_help=False,
)
# Manually add --help to avoid script exiting before SimulationApp help info message can be shown as well
parser.add_argument(
    "-h", "--help", action="store_true", help="Show this help message.", default=False
)

parser.add_argument(
    "--scene-description",
    type=str,
    help="The path to the scene description (.usd or .usdc or.usda file).",
    default=None,
)
parser.add_argument(
    "--robots",
    type=ast.literal_eval,
    help="The path to the robot descriptions (list.urdf or .xacro file).",
    default=[],
)
parser.add_argument(
    "--sim-robot-interface",
    type=str,
    help="The node class path for the simulation robot interface (e.g. my_packge.sim_robot_interface.SimRobotInterface).",
    default="px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface",
)
parser.add_argument(
    "--app-config",
    type=ast.literal_eval,
    help="Parameters for the simulation.Simulation class (window_resolution tuple, viewport_resolution tuple, renderer str)",
    default={},
)


args = parser.parse_args()

if args.help:
    parser.print_help()
    print("\n\n")


import rclpy
from rclpy.executors import MultiThreadedExecutor

from simulation import Simulation


# TODO: allow robot from usd as well? (e.g. combination of usd and xacro as soon as multiple robots are allowed)


def main():
    """Initialise the simulation, import robots and run the simulation step loop.

    Creates a :class:`~simulation.Simulation` instance, sets up a
    :class:`~px_isaacsim_urdf_importer.simulation_time_publisher.SimulationTimePublisher`
    and one :class:`~px_isaacsim_urdf_importer.sim_robot_interface.SimRobotInterface`
    per robot, then spins the ROS 2 executor until the simulation window is closed.
    """
    # TODO Finetune parameters to make motion more smoothly (e.g. with slamdog)
    simulation = Simulation(
        **args.app_config,
        scene_description=args.scene_description,
    )

    rclpy.init()

    from px_isaacsim_urdf_importer.simulation_time_publisher import (
        SimulationTimePublisher,
    )
    from px_isaacsim_urdf_importer.static_tf_broadcaster import StaticfTfBroadcaster

    physics_dt = simulation.world.get_physics_context().get_physics_dt()
    clock = SimulationTimePublisher(world=simulation.world, timer_period=physics_dt)

    executor = MultiThreadedExecutor()
    executor.add_node(clock)

    # TODO: Make prettier
    # TODO: Set force overwrite False if robot description already in list
    robot_descriptions = []
    sim_robot_interfaces = []
    force_overwrite = True
    if args.robots is not None:
        for robot_info in args.robots:
            if not "namespace" in robot_info.keys():
                robot_info["namespace"] = ""

            robot_pose = (robot_info.pop("position", None), robot_info.pop("orientation", None))

            robot_description = robot_info.pop("path")

            if robot_description in robot_descriptions:
                force_overwrite = False

            robot, ros2_control_info = simulation.import_robot(
                robot_description=robot_description,
                xacro_mappings=robot_info.pop("xacro_mappings", None),
                position=robot_pose[0],
                orientation=robot_pose[1],
                force_overwrite=robot_info.pop("force_overwrite", force_overwrite),
                import_config_parameters=robot_info.pop("import_config_parameters", None),
                namespace=robot_info["namespace"],
                draw_pointcloud=robot_info.pop("draw_pointcloud", None),
                executor=executor,
            )
            robot_descriptions.append(robot_description)

            sim_robot_interface_name = robot_info.pop(
                "sim_robot_interface", args.sim_robot_interface
            )
            robot_info.update(
                {
                    "robot": robot,
                    "world": simulation.world,
                    "ros2_control_info": ros2_control_info,
                }
            )
            sim_robot_interface = simulation.setup_sim_robot_interface(
                sim_robot_interface_name=sim_robot_interface_name, **robot_info
            )
            executor.add_node(sim_robot_interface)

            if (
                "publish_odometry" in robot_info.keys()
                and robot_info["publish_odometry"]
            ):
                namespace = robot_info["namespace"]
                namespace = namespace if namespace is not None else robot.name.lower()
                odom_tf_broadcaster = StaticfTfBroadcaster(
                    namespace=namespace,
                    node_name="odom_tf_" + robot.name.lower(),
                    child_frame_id="odom",
                    frame_id="world",
                    position=robot_pose[0],
                    orientation=robot_pose[1]
                )
                executor.add_node(odom_tf_broadcaster)

    simulation.world.reset()
    last_time_step = 0
    while simulation.is_running():
        if simulation.world.is_playing():
            current_time_step = simulation.world.current_time_step_index
            if last_time_step > current_time_step:
                simulation.world.reset()
            last_time_step = current_time_step
            executor.spin_once(timeout_sec=0.001)

        simulation.update()

    # TODO: Automatically (or with confirmation window) save current scene prim to a file before shutdown?
    executor.shutdown()
    clock.destroy_node()
    for sim_robot_interface in sim_robot_interfaces:
        sim_robot_interface.destroy_node()
    if simulation.urdf_importer is not None:
        for node in simulation.urdf_importer.contact_sensor_publishers:
            node.destroy_node()
    rclpy.shutdown()
    simulation.close()


if __name__ == "__main__":
    main()
