"""Sensor node + contact estimator + RViz2 + raw/LPF/EMA comparison (/ft_compare/*).

ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=lshape
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=finger
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=finger joints:=fake
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=finger joint_control:=true
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py position_min_N:=5.0 force_weighted_display:=true
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py ema_alpha:=0.2
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py start_sensor:=false filter_compare:=false
ros2 launch ~/kotaiho/in_hand_project/contact_sensing/contact_demo.launch.py part:=hand operating_mode:=5 goal_current:=400
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
# Passed to contact_node.py only when given; left empty, contact_config.json decides.
NODE_OVERRIDES = ("position_min_N", "show_low_force_estimate", "force_weighted_display")


def is_hand(context):
    return LaunchConfiguration("part").perform(context) == "hand"


def can_of(context, key, hand_default):
    """can_interface(2): explicit value, else can0 / can1 for part:=hand, else none (eCAN)."""
    value = LaunchConfiguration(key).perform(context).strip()
    if value in ("", "none") and is_hand(context):
        return hand_default
    return "" if value == "none" else value


def first_sensor(context):
    if LaunchConfiguration("start_sensor").perform(context).strip().lower() not in ("1", "true", "yes", "on"):
        return []
    cmd = ["python3", str(PROJECT / "ft_ros2_node.py")]
    can = can_of(context, "can_interface", "can0")
    if can:
        cmd += ["--ros-args", "-p", f"can_interface:={can}"]
    return [ExecuteProcess(cmd=cmd, cwd=str(PROJECT), output="screen")]


def hand_display(context):
    if not is_hand(context):
        return []
    return [ExecuteProcess(cmd=["python3", str(HERE / "hand_display_node.py")], cwd=str(HERE), output="screen")]


def contact_node(context):
    if is_hand(context):  # per-finger contact in the hand's world frame
        cmd = ["python3", str(HERE / "hand_contact_node.py"), "--ros-args"]
        value = LaunchConfiguration("position_min_N").perform(context).strip() if "position_min_N" in NODE_OVERRIDES else ""
        if value:
            cmd += ["-p", f"position_min_N:={float(value)}"]
        line = LaunchConfiguration("force_line").perform(context).strip().lower()
        cmd += ["-p", f"show_force_line:={'true' if line in ('1', 'true', 'yes') else 'false'}"]
        return [ExecuteProcess(cmd=cmd, cwd=str(HERE), output="screen")]
    cmd = ["python3", str(HERE / "contact_node.py"), "--ros-args",
           "-p", f"part:={LaunchConfiguration('part').perform(context)}"]
    for key in NODE_OVERRIDES:
        value = LaunchConfiguration(key).perform(context).strip()
        if value:
            cmd += ["-p", f"{key}:={value}"]
    return [ExecuteProcess(cmd=cmd, cwd=str(HERE), output="screen")]


def second_sensor(context):
    """can_interface2:=can1 -> a second AFT200 published on /aft200_2/wrench (raw values, not used for contact)."""
    can = can_of(context, "can_interface2", "can1")
    if not can or LaunchConfiguration("start_sensor").perform(context).strip().lower() not in (
            "1", "true", "yes", "on"):
        return []
    return [ExecuteProcess(
        cmd=["python3", str(PROJECT / "ft_ros2_node.py"), "--ros-args", "-r", "__node:=aft200_publisher_2",
             "-p", f"can_interface:={can}", "-p", "topic:=aft200_2/wrench", "-p", "frame_id:=aft200_2"],
        cwd=str(PROJECT), output="screen")]


def joint_node(context):
    """part:=finger: motor angles -> /finger/joint_states (joints:=motor | fake | none)."""
    mode = LaunchConfiguration("joints").perform(context).strip()
    if LaunchConfiguration("part").perform(context) not in ("finger", "hand") or mode == "none":
        return []
    cmd = ["python3", str(PROJECT / "finger_joint_state_node.py"), "--ros-args"]
    if is_hand(context):  # four motors (left 1, 2 / right 3, 4), any not connected are skipped
        cmd += ["-p", "ids:=[1, 2, 3, 4]", "-p", "joint_names:=id", "-p", "allow_missing:=true",
                "-p", "topic:=/hand/joint_states", "-p", f"calib:={PROJECT / 'hand_part' / 'hand_calib.json'}"]
    if mode == "fake":
        cmd += ["-p", "fake:=true"]
    elif LaunchConfiguration("joint_control").perform(context).strip().lower() in ("1", "true", "yes", "on"):
        cmd += ["-p", "control:=true"]
    elif LaunchConfiguration("joint_hold").perform(context).strip().lower() in ("1", "true", "yes", "on"):
        cmd += ["-p", "hold:=true"]
    for key in ("position_p_gain", "position_i_gain", "position_d_gain", "profile_velocity", "profile_acceleration"):
        value = LaunchConfiguration(key).perform(context).strip()
        cmd += ["-p", f"{key}:={int(value)}"]
    # operating_mode:=5 -> current-based position: each motor pushes with at most goal_current, so a blocked joint
    # holds with that force instead of going into Overload (empty = the node's default: 3 for hold, 5 for control)
    op = LaunchConfiguration("operating_mode").perform(context).strip()
    if op:
        cmd += ["-p", f"operating_mode:={int(op)}"]
        if int(op) == 5:
            cmd += ["-p", f"goal_current:={int(LaunchConfiguration('goal_current').perform(context).strip())}"]
    return [ExecuteProcess(cmd=cmd, cwd=str(PROJECT), output="screen")]


def slider_node(context):
    """part:=hand slider:=true: window with one slider per motor (raw goal tick, 2048 +- 1024)."""
    if not is_hand(context) or LaunchConfiguration("slider").perform(context).strip().lower() not in ("1", "true", "yes", "on"):
        return []
    return [ExecuteProcess(cmd=["python3", str(HERE / "joint_slider.py")], output="screen")]


def rviz_node(context):
    if LaunchConfiguration("rviz").perform(context).strip().lower() not in ("1", "true", "yes", "on"):
        return []
    # finger: fixed frame = part frame, so the finger is shown in the orientation of final_1.stl
    part = LaunchConfiguration("part").perform(context)
    name = {"finger": "contact_finger.rviz", "hand": "hand.rviz"}.get(part, "contact.rviz")
    return [ExecuteProcess(cmd=["rviz2", "-d", str(HERE / name)], output="log")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("start_sensor", default_value="true", description="run ft_ros2_node.py"),
        DeclareLaunchArgument("can_interface2", default_value="none",
                              description="second F/T sensor on this SocketCAN interface (e.g. can1) -> /aft200_2/wrench"),
        DeclareLaunchArgument("can_interface", default_value="none",
                              description="F/T sensor through SocketCAN (e.g. can0 = CANable) instead of the eCAN"),
        DeclareLaunchArgument("rviz", default_value="true", description="open RViz2"),
        DeclareLaunchArgument("slider", default_value="false",
                              description="part:=hand: slider window to move each motor (goal tick 1024..3072)"),
        DeclareLaunchArgument("part", default_value="cylinder", description="mounted part: cylinder | lshape | finger | hand (two fingers, can0 + can1)"),
        DeclareLaunchArgument("joints", default_value="motor",
                              description="part:=finger joint angles: motor (joint1 = ID4 lower, joint2 = ID3 upper) | fake | none"),
        DeclareLaunchArgument("joint_hold", default_value="true",
                              description="part:=finger: torque on at the present pose at start (one rigid finger)"),
        DeclareLaunchArgument("joint_control", default_value="false",
                              description="part:=finger: also drive the motors from /finger/joint_cmd [deg]"),
        DeclareLaunchArgument("position_p_gain", default_value="4800", description="part:=finger motors: position P gain (addr 84)"),
        DeclareLaunchArgument("position_i_gain", default_value="50", description="part:=finger motors: position I gain (addr 82)"),
        DeclareLaunchArgument("position_d_gain", default_value="4700", description="part:=finger motors: position D gain (addr 80)"),
        DeclareLaunchArgument("profile_velocity", default_value="30",
                              description="part:=finger/hand motors: move speed limit (addr 112, 1 = 0.229 rpm: 30 = 41 deg/s, 0 = no limit)"),
        DeclareLaunchArgument("profile_acceleration", default_value="8",
                              description="part:=finger/hand motors: move ramp (addr 108, 1 = 21.5 deg/s^2: 8 = 172, 0 = no ramp)"),
        DeclareLaunchArgument("operating_mode", default_value="",
                              description="part:=finger/hand motors: 5 = current-based position (force limited by "
                                          "goal_current), 3 = position; empty = node default (3 hold, 5 control)"),
        DeclareLaunchArgument("goal_current", default_value="400",
                              description="operating_mode:=5 only: current limit per motor (addr 102, 1 = 2.69 mA: "
                                          "400 = 1.08 A, about 1.9 N m on the XM430-W350 / 1.4 N m on the W210)"),
        DeclareLaunchArgument("filter_compare", default_value="true", description="run ft_filter_compare.py"),
        DeclareLaunchArgument("ema_alpha", default_value="0.1", description="EMA alpha for /ft_compare/ema"),
        DeclareLaunchArgument("compare_tare", default_value="true", description="zero /ft_compare/* at start"),
        DeclareLaunchArgument("position_min_N", default_value="", description="override config: min |F| [N] for a point"),
        DeclareLaunchArgument("force_line", default_value="false",
                              description="part:=hand: draw the green force line (true/false)"),
        DeclareLaunchArgument("show_low_force_estimate", default_value="",
                              description="override config: show grey point below position_min_N (true/false)"),
        DeclareLaunchArgument("force_weighted_display", default_value="",
                              description="override config: |F|^2-weighted display smoothing (true/false)"),
        OpaqueFunction(function=first_sensor),
        OpaqueFunction(function=second_sensor),
        OpaqueFunction(function=contact_node),
        OpaqueFunction(function=hand_display),
        OpaqueFunction(function=joint_node),
        OpaqueFunction(function=slider_node),
        ExecuteProcess(
            cmd=["python3", str(PROJECT / "ft_filter_compare.py"), "--ros-args",
                 "-p", ["ema_alpha:=", LaunchConfiguration("ema_alpha")],
                 "-p", ["tare:=", LaunchConfiguration("compare_tare")]],
            cwd=str(PROJECT),
            output="screen",
            condition=IfCondition(LaunchConfiguration("filter_compare")),
        ),
        OpaqueFunction(function=rviz_node),
    ])
