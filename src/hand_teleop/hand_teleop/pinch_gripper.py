"""Pinch gripper: pinching with the right hand closes the gripper, opening the fingers opens it.

Acts only while the teleop is engaged; otherwise the gripper keeps its last state.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Float64MultiArray


class PinchGripper(Node):

    def __init__(self):
        super().__init__('pinch_gripper')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.close_threshold = param('close_threshold', 0.025)   # [m] close below this
        self.open_threshold = param('open_threshold', 0.045)     # [m] open above this
        self.hold_time = param('hold_time', 0.15)                # [s]
        self.open_position = param('open_position', 0.0)         # [rad] finger joint
        self.closed_position = param('closed_position', 0.7)     # [rad]

        self.engaged = False
        self.closed = False         # what we are asking the gripper to be
        self.change_since = None    # when the fingers started asking for a change

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'teleop/engaged', self.on_engaged, latched)
        self.create_subscription(Float32, 'hand/pinch', self.on_pinch, qos_profile_sensor_data)
        self.command_pub = self.create_publisher(
            Float64MultiArray, '/gripper_controller/commands', 10)

    def on_engaged(self, msg):
        self.engaged = msg.data
        self.change_since = None

    def on_pinch(self, msg):
        if not self.engaged:
            return
        if self.closed and msg.data > self.open_threshold:
            wants_change = True
        elif not self.closed and msg.data < self.close_threshold:
            wants_change = True
        else:
            wants_change = False

        if wants_change:
            if self.change_since is None:
                self.change_since = time.monotonic()
            elif time.monotonic() - self.change_since >= self.hold_time:
                self.closed = not self.closed
                self.change_since = None
        else:
            self.change_since = None

        self.send_command()

    def send_command(self):
        position = self.closed_position if self.closed else self.open_position
        self.command_pub.publish(Float64MultiArray(data=[position]))


def main():
    rclpy.init()
    node = PinchGripper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()