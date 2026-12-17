"""Scripted tool velocities for MoveIt Servo.

Checks the path Servo -> forward_position_controller -> Gazebo without the hand
tracker: the tool moves up 10 cm, back down, 10 cm along x and back. Commands go
to the same topic the hand teleoperation node will use.
Servo must be started first: ros2 service call /servo_node/start_servo std_srvs/srv/Trigger {}
"""

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter

TOPIC = '/servo_node/delta_twist_cmds'
FRAME = 'base_link'
RATE_HZ = 50.0
SPEED = 0.05  # m/s

STEPS = [  # (duration [s], direction in base_link, label)
    (2.0, (0.0, 0.0, 1.0), 'up 10 cm'),
    (1.0, (0.0, 0.0, 0.0), 'hold'),
    (2.0, (0.0, 0.0, -1.0), 'down 10 cm'),
    (1.0, (0.0, 0.0, 0.0), 'hold'),
    (2.0, (1.0, 0.0, 0.0), '+x 10 cm'),
    (1.0, (0.0, 0.0, 0.0), 'hold'),
    (2.0, (-1.0, 0.0, 0.0), '-x 10 cm'),
]


class ServoTwistTest(Node):

    def __init__(self):
        # Servo compares each command's timestamp with Gazebo's clock, so this node
        # must use that clock too.
        super().__init__('servo_twist_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(TwistStamped, TOPIC, 10)
        self.step = 0
        self.step_start = None
        self.done = False
        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info('Waiting for the Gazebo clock...')

    def tick(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return  # no /clock message received yet
        if self.step_start is None:
            self.start_step(now)

        duration = STEPS[self.step][0]
        if (now - self.step_start).nanoseconds * 1e-9 >= duration:
            self.step += 1
            if self.step == len(STEPS):
                self.publish(now, (0.0, 0.0, 0.0))
                self.get_logger().info('Done')
                self.done = True
                return
            self.start_step(now)

        self.publish(now, STEPS[self.step][1])

    def start_step(self, now):
        self.step_start = now
        duration, _, label = STEPS[self.step]
        self.get_logger().info(f'Step {self.step + 1}/{len(STEPS)}: {label} ({duration:.0f} s)')

    def publish(self, now, direction):
        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = FRAME
        msg.twist.linear.x = SPEED * direction[0]
        msg.twist.linear.y = SPEED * direction[1]
        msg.twist.linear.z = SPEED * direction[2]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ServoTwistTest()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
