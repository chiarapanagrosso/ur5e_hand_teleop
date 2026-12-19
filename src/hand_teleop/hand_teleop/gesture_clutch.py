"""Gesture clutch: holding a gesture for hold_time seconds engages or releases the teleop.

Closed_Fist held -> engage, Open_Palm held -> release (gesture names from /hand/gesture).
It only asks teleop_mapper, through teleop/set_engaged; the mapper owns the state.
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class GestureClutch(Node):

    def __init__(self):
        super().__init__('gesture_clutch')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.hold_time = param('hold_time', 0.5)
        self.engage_gesture = param('engage_gesture', 'Closed_Fist')
        self.release_gesture = param('release_gesture', 'Open_Palm')
        self.engaged = False
        self.gesture = 'None'
        self.gesture_since = time.monotonic()
        self.acted = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'teleop/engaged', self.on_state, latched)
        self.create_subscription(String, 'hand/gesture', self.on_gesture,
                                 qos_profile_sensor_data)
        self.client = self.create_client(SetBool, 'teleop/set_engaged')

    def on_state(self, msg):
        self.engaged = msg.data

    def on_gesture(self, msg):
        now = time.monotonic()
        if msg.data != self.gesture:
            self.gesture = msg.data
            self.gesture_since = now
            self.acted = False

        held_time = now - self.gesture_since

        if not self.acted and held_time >= self.hold_time:
            if self.gesture == self.engage_gesture and not self.engaged:
                self.request(True)
                self.acted = True
            elif self.gesture == self.release_gesture and self.engaged:
                self.request(False)
                self.acted = True

    def request(self, engage):
        """Ask teleop_mapper to engage (True) or release (False)."""
        if not self.client.service_is_ready():
            self.get_logger().warn('teleop_mapper is not running')
            return
        self.get_logger().info(f'Calling teleop_mapper to {"engage" if engage else "release"}')
        future = self.client.call_async(SetBool.Request(data=engage))
        future.add_done_callback(self.on_reply)

    def on_reply(self, future):
        reply = future.result()
        if not reply.success:
            self.get_logger().warn(f'Mapper refused: {reply.message}')


def main():
    rclpy.init()
    node = GestureClutch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()