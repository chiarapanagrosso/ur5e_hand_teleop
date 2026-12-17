"""Keyboard clutch for the teleoperation: space engages/releases, q releases and quits.

Run it in its own terminal and keep that terminal focused. It only asks
teleop_mapper to switch; the mapper decides and reports its state.
"""

import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class TeleopKeyboard(Node):

    def __init__(self):
        super().__init__('teleop_keyboard')
        self.engaged = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'teleop/engaged', self.on_state, latched)
        self.client = self.create_client(SetBool, 'teleop/set_engaged')

    def on_state(self, msg):
        if msg.data != self.engaged:
            print('ENGAGED: the robot follows your hand' if msg.data else 'RELEASED', flush=True)
        self.engaged = msg.data

    def toggle(self):
        if not self.client.service_is_ready():
            print('teleop_mapper is not running', flush=True)
            return None
        future = self.client.call_async(SetBool.Request(data=not self.engaged))
        future.add_done_callback(self.on_reply)
        return future

    def on_reply(self, future):
        reply = future.result()
        if not reply.success:
            print(f'Cannot engage: {reply.message}', flush=True)

    def release_and_wait(self, timeout=1.0):
        if not self.engaged:
            return
        future = self.toggle()
        deadline = time.monotonic() + timeout
        while future is not None and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    rclpy.init()
    node = TeleopKeyboard()
    print('Space: engage / release    q: quit', flush=True)
    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())  # get each key immediately, without Enter
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0.0)[0]:  # was a key pressed?
                key = sys.stdin.read(1)
                if key == ' ':
                    node.toggle()
                elif key == 'q':
                    node.release_and_wait()  # never quit while the robot is engaged
                    break
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)  # give the terminal back
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
