#!/usr/bin/env python3
"""Launch the project MuJoCo simulator and its synchronized RViz display."""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    project = Path(__file__).resolve().parents[2]
    walk_dir = project / "projects" / "spotmicro_walk"
    model = walk_dir / "spot_micro_walk.xml"
    simulator = walk_dir / "walk_sim_node.py"

    rviz_share = Path(get_package_share_directory("spot_micro_rviz"))
    xacro_path = rviz_share / "urdf" / "spot_micro.urdf.xacro"
    rviz_config = rviz_share / "rviz" / "spot_micro.rviz"
    robot_description = subprocess.check_output(
        ["xacro", str(xacro_path)], text=True
    )

    return LaunchDescription(
        [
            ExecuteProcess(
                cmd=[
                    sys.executable,
                    str(simulator),
                    "--ros-args",
                    "-p", f"model_path:={model}",
                    "-p", "servo_max_angle_deg:=100.0",
                    "-p", "use_mujoco_viewer:=true",
                ],
                output="screen",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="spotmicro_walk_robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="spotmicro_walk_rviz",
                arguments=["-d", str(rviz_config)],
                output="screen",
            ),
        ]
    )


def main() -> int:
    service = LaunchService()
    service.include_launch_description(generate_launch_description())
    return service.run()


if __name__ == "__main__":
    raise SystemExit(main())
