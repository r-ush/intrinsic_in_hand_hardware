"""Compare the local model and PF in RViz on the same force thresholds."""
import math
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent


def estimators(context):
    threshold = float(LaunchConfiguration("position_min_N").perform(context))
    if not math.isfinite(threshold) or threshold <= 0:
        raise ValueError("position_min_N must be positive")
    # Use a shared release threshold for low-force measurements.
    common = ["-p", f"position_min_N:={threshold}",
              "-p", f"force_on_N:={threshold}",
              "-p", f"force_off_N:={threshold * 0.7}"]
    pf = ExecuteProcess(cmd=["python3", str(HERE / "cff_contact_node.py"), "--ros-args",
                             "-p", ["minimal:=", LaunchConfiguration("minimal")], *common],
                        output="screen")
    # Avoid mixing local estimates with the robot launcher's original topics.
    model = ExecuteProcess(cmd=["python3", str(HERE.parent / "hand_contact_node.py"), "--ros-args",
                                "-r", "__node:=jy_model_compare",
                                "-r", "/hand/contact:=/jyahn/compare/contact",
                                "-r", "/hand/left/contact_point:=/jyahn/compare/left/contact_point",
                                "-r", "/hand/right/contact_point:=/jyahn/compare/right/contact_point",
                                *common], output="screen")
    return [pf, model]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("minimal", default_value="false", choices=["true","false"],
                              description="PF only: skip input LPF and calibration; keep tare, rotation and gravity"),
        DeclareLaunchArgument("rviz", default_value="true", description="open comparison RViz"),
        DeclareLaunchArgument("position_min_N", default_value="0.5",
                              description="Shared start/display threshold in N; release at 70 percent"),
        OpaqueFunction(function=estimators),
        ExecuteProcess(cmd=["rviz2", "-d", str(HERE / "cff.rviz")], output="log",
                       condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
