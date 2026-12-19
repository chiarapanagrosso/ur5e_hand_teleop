"""Geometry that turns MediaPipe hand landmarks into a metric palm pose.

Frames:
    camera optical frame: x right, y down, z forward (out of the lens).
    palm frame:           origin at the palm centre,
                          x from the wrist towards the middle-finger knuckle,
                          y towards the thumb side of the palm,
                          z = x cross y (out of the back of a right hand,
                          out of the palm of a left hand).
"""

import math

import cv2
import numpy as np

WRIST = 0
THUMB_TIP = 4
INDEX_MCP = 5
INDEX_TIP = 8
MIDDLE_MCP = 9
RING_MCP = 13
PINKY_MCP = 17
PALM_LANDMARKS = (WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP)

_EPS = 1e-9


def camera_matrix(width, height, horizontal_fov_deg):
    """Pinhole intrinsics from the image size and an assumed horizontal field of view."""
    f = 0.5 * width / math.tan(0.5 * math.radians(horizontal_fov_deg))
    return np.array([[f, 0.0, 0.5 * width],
                     [0.0, f, 0.5 * height],
                     [0.0, 0.0, 1.0]])


def hand_points_in_camera(world_points, image_points, K):
    """Place the 21 landmarks in the camera frame, in metres.

    MediaPipe gives each landmark twice: in pixels (image_points, (21, 2)) and in
    metres relative to the hand (world_points, (21, 3)). Solving PnP between the
    two recovers where the hand is relative to the camera, including its distance.
    Returns a (21, 3) array, or None if no valid solution in front of the camera.
    """
    ok, rvec, tvec = cv2.solvePnP(
        np.ascontiguousarray(world_points, dtype=np.float64),
        np.ascontiguousarray(image_points, dtype=np.float64),
        K, None, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    points = world_points @ R.T + tvec.reshape(1, 3)
    if np.any(points[:, 2] <= 0.0):
        return None
    return points


def palm_frame(points):
    """Palm origin (3,) and rotation matrix (3, 3) whose columns are the palm axes."""
    origin = points[list(PALM_LANDMARKS)].mean(axis=0)
    x = points[MIDDLE_MCP] - points[WRIST]
    nx = np.linalg.norm(x)
    if nx < _EPS:
        return None
    x = x / nx
    y = points[INDEX_MCP] - points[PINKY_MCP]
    y = y - y.dot(x) * x
    ny = np.linalg.norm(y)
    if ny < _EPS:
        return None
    y = y / ny
    z = np.cross(x, y)
    return origin, np.column_stack((x, y, z))



def pinch_distance(image_points, z, K):
    """Distance between thumb tip and index tip, in metres."""
    pixels = np.linalg.norm(image_points[THUMB_TIP] - image_points[INDEX_TIP])
    return float(pixels * z / K[0, 0])

def rotation_to_quaternion(R):
    """Rotation matrix to quaternion (x, y, z, w)."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = 2.0 * math.sqrt(trace + 1.0)
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)
