"""Subscribe to the operator target for observation; never publish commands."""
from rclpy.qos import qos_profile_sensor_data
from teleop_interfaces.msg import ArmCommand


def subscribe_arm_source(node, callback):
    return node.create_subscription(
        ArmCommand, '/teleop/arm_commands', callback, qos_profile_sensor_data)
