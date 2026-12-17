"""Position and orientation teleoperation: the robot tool follows the hand through MoveIt Servo.

While engaged, the tool's targets are its pose at engage plus the hand's motion
since then, turned into robot axes:
    target     = tool_ref + scale * axis_map @ (hand_now - hand_ref)
    target_rot = turn * tool_rot_ref,  turn = hand rotation since engage in robot axes
Proportional laws turn the remaining position and orientation errors into
linear and angular velocities for Servo.

Engage/release: service teleop/set_engaged (std_srvs/SetBool).
Current state:  topic teleop/engaged (std_msgs/Bool, latched).
"""

import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener


def low_pass_alpha(dt, cutoff_hz):
    """Fraction of the gap to a new measurement that a first-order low-pass closes in dt."""
    return dt / (dt + 1.0 / (2.0 * math.pi * cutoff_hz))


def limit_norm(vector, max_norm):
    """Shorten a vector to at most max_norm, keeping its direction."""
    norm = np.linalg.norm(vector)
    if norm > max_norm:
        return vector * (max_norm / norm)
    return vector


class TeleopMapper(Node):

    def __init__(self):
        super().__init__('teleop_mapper')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.base_frame = param('base_frame', 'base_link')
        self.tool_frame = param('tool_frame', 'tool0')
        self.scale = param('scale', 2.0)
        self.axis_map = np.array(param(
            'axis_map', [0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0])).reshape(3, 3)
        self.cutoff_hz = param('filter_cutoff_hz', 2.0)
        self.gain = param('gain', 3.0)
        self.max_speed = param('max_speed', 0.20)
        self.hand_timeout = param('hand_timeout', 0.3)
        self.ws_min = np.array(param('workspace_min', [0.34, -0.12, 0.20]))
        self.ws_max = np.array(param('workspace_max', [0.64, 0.38, 0.60]))
        self.control_orientation = param('control_orientation', True)
        self.rotation_map = np.array(param('rotation_map', [0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, -1.0, 0.0])).reshape(3, 3)
        self.rot_scale = param('rotation_scale', 1.0)
        self.ori_cutoff_hz = param('orientation_filter_cutoff_hz', 1.5)
        self.ang_gain = param('angular_gain', 3.0)
        self.max_speed_ang = param('max_angular_speed', 0.8)
        self.max_rotation = math.radians(param('max_rotation_deg', 90.0))
        rate = param('rate', 50.0)

        self.hand = None             # filtered hand position, camera frame [m]
        self.hand_rot = None         # filtered hand orientation, camera frame
        self.hand_wall_time = None   # laptop-clock time of the last hand pose
        self.engaged = False
        self.hand_ref = None
        self.hand_rot_ref = None
        self.tool_ref = None
        self.tool_rot_ref = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(
            PoseStamped, 'hand/pose', self.on_hand_pose, qos_profile_sensor_data)
        self.twist_pub = self.create_publisher(TwistStamped, '/servo_node/delta_twist_cmds', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.engaged_pub = self.create_publisher(Bool, 'teleop/engaged', latched)
        self.create_service(SetBool, 'teleop/set_engaged', self.on_set_engaged)
        self.start_servo_client = self.create_client(Trigger, '/servo_node/start_servo')
        self.create_timer(1.0 / rate, self.tick)

        self.publish_state()
        self.start_servo()

    def start_servo(self):
        if not self.start_servo_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('Servo is not running: start servo_sim.launch.py first')
            return
        future = self.start_servo_client.call_async(Trigger.Request())
        future.add_done_callback(
            lambda f: self.get_logger().info(f'Servo started: {f.result().success}'))

    def on_hand_pose(self, msg):
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        q = msg.pose.orientation
        r = Rotation.from_quat([q.x, q.y, q.z, q.w])
        # The tracker runs on the laptop clock and this node on Gazebo's, so the age
        # of hand data is measured with the laptop clock at arrival.
        now = time.monotonic()
        if self.hand is None or now - self.hand_wall_time > self.hand_timeout:
            self.hand, self.hand_rot = p, r  # first pose after a gap: restart both filters
        else:
            dt = now - self.hand_wall_time
            self.hand = self.hand + low_pass_alpha(dt, self.cutoff_hz) * (p - self.hand)
            # Rotations cannot be averaged number by number: take the rotation still
            # missing to reach the new measurement and apply only a fraction of it.
            missing_rot = (self.hand_rot.inv() * r).as_rotvec()
            self.hand_rot = self.hand_rot * Rotation.from_rotvec(
                low_pass_alpha(dt, self.ori_cutoff_hz) * missing_rot)
        self.hand_wall_time = now

    def hand_fresh(self):
        return (self.hand is not None
                and time.monotonic() - self.hand_wall_time < self.hand_timeout)

    def tool_pose(self):
        """Tool position and orientation in base_frame, or None if TF cannot tell yet."""
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.tool_frame, Time())
        except TransformException:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return np.array([t.x, t.y, t.z]), Rotation.from_quat([q.x, q.y, q.z, q.w])

    def on_set_engaged(self, request, response):
        if request.data and not self.engaged:
            if not self.hand_fresh():
                response.success, response.message = False, 'no hand visible'
                return response
            pose = self.tool_pose()
            if pose is None:
                response.success, response.message = False, 'robot pose not available'
                return response
            tool, tool_rot = pose
            self.hand_ref, self.tool_ref = self.hand.copy(), tool
            # Rotation objects are never changed in place, so no copy is needed.
            self.hand_rot_ref, self.tool_rot_ref = self.hand_rot, tool_rot
            self.set_engaged(True, 'engaged')
        elif not request.data and self.engaged:
            self.set_engaged(False, 'released')
        response.success = True
        response.message = 'engaged' if self.engaged else 'released'
        return response

    def tick(self):
        if not self.engaged:
            return  # send nothing: Servo keeps the robot still
        if not self.hand_fresh():
            self.set_engaged(False, 'released: hand lost')
            return
        pose = self.tool_pose()
        if pose is None:
            return
        tool, tool_rot = pose

        target = self.tool_ref + self.scale * self.axis_map @ (self.hand - self.hand_ref)
        target = np.clip(target, self.ws_min, self.ws_max)
        linear = limit_norm(self.gain * (target - tool), self.max_speed)

        angular = np.zeros(3)
        if self.control_orientation:
            hand_turn = (self.hand_rot * self.hand_rot_ref.inv()).as_rotvec()  # camera axes
            turn = self.rot_scale * self.rotation_map  @ hand_turn
            turn = limit_norm(turn, self.max_rotation)
            target_rot = Rotation.from_rotvec(turn) * self.tool_rot_ref
            error = (target_rot * tool_rot.inv()).as_rotvec()  # robot axes
            angular = limit_norm(self.ang_gain * error, self.max_speed_ang)

        self.send_velocity(linear, angular)

    def set_engaged(self, engaged, reason):
        self.engaged = engaged
        if not engaged:
            self.send_velocity(np.zeros(3), np.zeros(3))  # stop now rather than at Servo's timeout
        self.get_logger().info(reason)
        self.publish_state()

    def publish_state(self):
        self.engaged_pub.publish(Bool(data=self.engaged))

    def send_velocity(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.twist.linear.x = float(linear[0])
        msg.twist.linear.y = float(linear[1])
        msg.twist.linear.z = float(linear[2])
        msg.twist.angular.x = float(angular[0])
        msg.twist.angular.y = float(angular[1])
        msg.twist.angular.z = float(angular[2])
        self.twist_pub.publish(msg)


def main():
    rclpy.init()
    node = TeleopMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
