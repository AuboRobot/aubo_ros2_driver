"""Apply driver-owned hardware settings to the public description model."""
from pathlib import Path
import xml.etree.ElementTree as ET


A3_MODELS = ("aubo_A3", "aubo_A3_L", "aubo_A3_R")


def a3_model_path(model, extension):
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("aubo_ros2_driver")) / "urdf" / f"{model}.{extension}"


def a3_control_description(model):
    root = ET.parse(a3_model_path(model, "urdf")).getroot()
    control = ET.SubElement(root, "ros2_control", name="auboHardwareInterface", type="system")
    ET.SubElement(control, "hardware")
    joints = []
    for joint in root.findall('joint[@type="revolute"]'):
        name = joint.attrib["name"]
        joints.append(name)
        interface = ET.SubElement(control, "joint", name=name)
        position = ET.SubElement(interface, "command_interface", name="position")
        limit = joint.find("limit")
        ET.SubElement(position, "param", name="min").text = limit.attrib["lower"]
        ET.SubElement(position, "param", name="max").text = limit.attrib["upper"]
        ET.SubElement(interface, "command_interface", name="velocity")
        position = ET.SubElement(interface, "state_interface", name="position")
        ET.SubElement(position, "param", name="initial_value").text = "0.0"
        velocity = ET.SubElement(interface, "state_interface", name="velocity")
        ET.SubElement(velocity, "param", name="initial_value").text = "0.0"
    return ET.tostring(root, encoding="unicode"), joints


def configure_a3_controllers(config, joints):
    for name in ("joint_trajectory_controller", "forward_command_controller_position"):
        controller = config.get(name)
        if controller is None:
            continue
        params = controller["ros__parameters"]
        if name == "joint_trajectory_controller":
            params["a3_tcp_guard"] = True
        original_joints = params["joints"]
        params["joints"] = list(joints)
        if "constraints" in params:
            constraints = params["constraints"]
            for joint in set(original_joints) - set(joints):
                constraints.pop(joint, None)
            # Mode 1 servo stops short of a spline endpoint. A measured move to
            # zero settled at 0.080 rad with velocity already inside
            # stopped_velocity_tolerance, so the 0.01 rad goal cannot succeed.
            for joint in joints:
                constraints[joint] = {"goal": 0.10}


def hardware_name(xml):
    systems = ET.fromstring(xml).findall("ros2_control")
    if len(systems) != 1 or not systems[0].get("name"):
        raise ValueError("Expected exactly one named ros2_control system")
    return systems[0].get("name")


def configure_hardware(xml, use_fake_hardware, robot_ip, control_period,
                       servo_period, servo_mode, fake_sensor_commands="false",
                       robot_name="", read_only=False, expected_model="",
                       tcp_speed_limit_enabled=True, tcp_tool_offset_max_m=0.10):
    root = ET.fromstring(xml)
    systems = root.findall("ros2_control")
    if len(systems) != 1:
        raise ValueError("Expected exactly one ros2_control system")
    hardware = systems[0].find("hardware")
    if hardware is None:
        raise ValueError("Missing ros2_control hardware")
    hardware.clear()
    ET.SubElement(hardware, "plugin").text = (
        "mock_components/GenericSystem" if use_fake_hardware
        else "aubo_driver/AuboHardwareInterface")
    parameters = ({"mock_sensor_commands": fake_sensor_commands,
                   "mock_gpio_commands": fake_sensor_commands, "state_following_offset": "0.0"}
                  if use_fake_hardware else {
                      "robot_ip": robot_ip, "control_period": control_period,
                      "servo_period": servo_period, "servo_mode": servo_mode})
    if not use_fake_hardware:
        if robot_name:
            parameters["robot_name"] = robot_name
        if read_only:
            parameters["read_only"] = "true"
        if expected_model:
            parameters["expected_model"] = expected_model
        if root.get("name") in A3_MODELS:
            parameters["a3_tcp_guard"] = "true"
            parameters["tcp_speed_limit_enabled"] = str(tcp_speed_limit_enabled).lower()
            parameters["tcp_tool_offset_max_m"] = tcp_tool_offset_max_m
    for name, value in parameters.items():
        ET.SubElement(hardware, "param", name=name).text = str(value)
    status = systems[0].find('gpio[@name="motion_status"]')
    if status is None:
        status = ET.SubElement(systems[0], "gpio", name="motion_status")
    interface = status.find('state_interface[@name="execution_state"]')
    if interface is None:
        interface = ET.SubElement(status, "state_interface", name="execution_state")
    initial = interface.find('param[@name="initial_value"]')
    if initial is None:
        initial = ET.SubElement(interface, "param", name="initial_value")
    initial.text = "0.0" if use_fake_hardware else "1.0"
    return ET.tostring(root, encoding="unicode")
