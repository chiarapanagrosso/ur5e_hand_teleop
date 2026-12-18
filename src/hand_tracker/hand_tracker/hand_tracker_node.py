"""Laptop-webcam hand tracker with MediaPipe's Gesture Recognizer.

Publishes, in the camera optical frame (parameter camera_frame):
    /hand/pose            geometry_msgs/PoseStamped   palm pose, metres
    /hand/pinch           std_msgs/Float32            thumb-index distance, metres
    /hand/confidence      std_msgs/Float32            MediaPipe hand score, 0 when no hand
    /hand/gesture         std_msgs/String             e.g. Closed_Fist, Open_Palm; 'None' when
                                                      no hand or the gesture score is too low
    /hand/image_annotated sensor_msgs/Image           camera image with landmarks drawn
    TF camera_frame -> palm_frame

Pose and pinch are only published while a hand is tracked. They are raw:
filtering belongs to the teleoperation node that consumes them.
"""

import os
import time

import cv2
import mediapipe as mp
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from mediapipe.tasks import python as mp_tasks
from mediapipe.tasks.python import vision
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String
from tf2_ros import TransformBroadcaster

from hand_tracker.palm_pose import (camera_matrix, hand_points_in_camera, palm_frame,
                                    pinch_distance, rotation_to_quaternion)


class HandTrackerNode(Node):

    def __init__(self):
        super().__init__('hand_tracker')
        param = lambda name, default: self.declare_parameter(name, default).value
        camera_index = param('camera_index', 0)
        width = param('width', 640)
        height = param('height', 480)
        fps = param('fps', 30)
        horizontal_fov_deg = param('horizontal_fov_deg', 65.0)
        self.camera_frame = param('camera_frame', 'hand_camera')
        self.palm_frame = param('palm_frame', 'hand_palm')
        min_detection_confidence = param('min_detection_confidence', 0.6)
        min_presence_confidence = param('min_hand_presence_confidence', 0.5)
        min_tracking_confidence = param('min_tracking_confidence', 0.5)
        self.min_gesture_score = param('min_gesture_score', 0.6)
        self.publish_tf = param('publish_tf', True)
        self.publish_image = param('publish_image', True)
        self.show_window = param('show_window', True)
        self.mirror_display = param('mirror_display', True)

        self.cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'Cannot open camera /dev/video{camera_index}')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.K = camera_matrix(actual_w, actual_h, horizontal_fov_deg)
        self.get_logger().info(
            f'Camera /dev/video{camera_index} opened at {actual_w}x{actual_h}, '
            f'{self.cap.get(cv2.CAP_PROP_FPS):.0f} fps reported by the driver')

        # One model gives both the hand landmarks and the gesture.
        model_path = os.path.join(get_package_share_directory('hand_tracker'),
                                  'models', 'gesture_recognizer.task')
        options = vision.GestureRecognizerOptions(
            base_options=mp_tasks.BaseOptions(model_asset_path=model_path),
            running_mode=vision.RunningMode.VIDEO,
            num_hands=1,
            min_hand_detection_confidence=min_detection_confidence,
            min_hand_presence_confidence=min_presence_confidence,
            min_tracking_confidence=min_tracking_confidence)
        self.recognizer = vision.GestureRecognizer.create_from_options(options)

        self.pose_pub = self.create_publisher(PoseStamped, 'hand/pose', qos_profile_sensor_data)
        self.pinch_pub = self.create_publisher(Float32, 'hand/pinch', qos_profile_sensor_data)
        self.conf_pub = self.create_publisher(Float32, 'hand/confidence', qos_profile_sensor_data)
        self.gesture_pub = self.create_publisher(String, 'hand/gesture', qos_profile_sensor_data)
        self.image_pub = self.create_publisher(
            Image, 'hand/image_annotated', qos_profile_sensor_data)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.last_time = time.monotonic()
        self.last_timestamp_ms = -1
        self.loop_hz = 0.0

    def step(self):
        """Process one camera frame. Returns False when the user asks to quit."""
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn('No frame from camera', throttle_duration_sec=2.0)
            return True
        stamp = self.get_clock().now().to_msg()

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
        # VIDEO mode needs a timestamp that grows with every frame.
        timestamp_ms = max(int(time.monotonic() * 1000), self.last_timestamp_ms + 1)
        self.last_timestamp_ms = timestamp_ms
        result = self.recognizer.recognize_for_video(mp_image, timestamp_ms)

        tracked = False
        status = 'no hand'
        gesture_name = 'None'
        if result.hand_landmarks and result.hand_world_landmarks:
            landmarks = result.hand_landmarks[0]
            world_landmarks = result.hand_world_landmarks[0]
            handedness = result.handedness[0][0]
            side = 'left' if handedness.category_name == 'Left' else 'right'

            if result.gestures and result.gestures[0]:
                gesture = result.gestures[0][0]
                if gesture.score >= self.min_gesture_score:
                    gesture_name = gesture.category_name

            h, w = frame.shape[:2]
            image_points = np.array([[p.x * w, p.y * h] for p in landmarks])
            world_points = np.array([[p.x, p.y, p.z] for p in world_landmarks])
            points = hand_points_in_camera(world_points, image_points, self.K)
            frame_result = palm_frame(points) if points is not None else None

            if frame_result is not None:
                origin, R = frame_result
                pinch = pinch_distance(points)
                self.publish_pose(stamp, origin, rotation_to_quaternion(R))
                self.pinch_pub.publish(Float32(data=pinch))
                self.conf_pub.publish(Float32(data=float(handedness.score)))
                tracked = True
                status = (f'{side} hand  {gesture_name}  z={origin[2]:.2f} m  '
                          f'pinch={pinch * 1000:.0f} mm')

            for x, y in image_points:
                cv2.circle(frame, (int(x), int(y)), 3, (0, 255, 0), -1)

        # Published every frame, so a listener always knows the current gesture.
        self.gesture_pub.publish(String(data=gesture_name))
        if not tracked:
            self.conf_pub.publish(Float32(data=0.0))

        now = time.monotonic()
        dt = now - self.last_time
        self.last_time = now
        if dt > 0.0:
            self.loop_hz = 0.9 * self.loop_hz + 0.1 / dt

        shown = cv2.flip(frame, 1) if self.mirror_display else frame
        color = (0, 200, 0) if tracked else (0, 0, 255)
        cv2.putText(shown, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
        cv2.putText(shown, f'{self.loop_hz:.1f} Hz', (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        if self.publish_image:
            self.publish_annotated(stamp, shown)
        if self.show_window:
            try:
                cv2.imshow('hand_tracker (press q to quit)', shown)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    return False
            except cv2.error as exc:
                self.get_logger().warn(f'Cannot open a window, continuing without it: {exc}')
                self.show_window = False
        return True

    def publish_pose(self, stamp, origin, quat):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.camera_frame
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, origin)
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = map(float, quat)
        self.pose_pub.publish(msg)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header = msg.header
            tf.child_frame_id = self.palm_frame
            tf.transform.translation.x = msg.pose.position.x
            tf.transform.translation.y = msg.pose.position.y
            tf.transform.translation.z = msg.pose.position.z
            tf.transform.rotation = msg.pose.orientation
            self.tf_broadcaster.sendTransform(tf)

    def publish_annotated(self, stamp, image):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.camera_frame
        msg.height, msg.width = image.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data.frombytes(np.ascontiguousarray(image).tobytes())
        self.image_pub.publish(msg)

    def close(self):
        self.recognizer.close()
        self.cap.release()
        if self.show_window:
            cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = HandTrackerNode()
    try:
        while rclpy.ok() and node.step():
            rclpy.spin_once(node, timeout_sec=0.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
