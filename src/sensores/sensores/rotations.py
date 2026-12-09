"""Small rotation helpers (quaternions as (w, x, y, z), matrices as 3x3 nested lists)."""

import math


def quaternion_from_rpy(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def matrix_from_quaternion(q):
    w, x, y, z = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]


def matrix_from_rpy(roll: float, pitch: float, yaw: float):
    return matrix_from_quaternion(quaternion_from_rpy(roll, pitch, yaw))


def rotate(matrix, v):
    return tuple(sum(matrix[i][j] * v[j] for j in range(3)) for i in range(3))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def euler_from_quaternion(q):
    """(roll, pitch, yaw) in radians, ZYX convention (yaw about z, then pitch about y, then roll
    about x). Pitch is limited to ±pi/2 (gimbal lock there)."""
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def lever_arm_compensation(acc, angular_velocity, angular_accel, position):
    """Acceleration of the body origin from the one measured at `position` (rigid body):
    a_origin = a_point - alpha x r - omega x (omega x r)."""
    tangential = cross(angular_accel, position)
    centripetal = cross(angular_velocity, cross(angular_velocity, position))
    return tuple(a - t - c for a, t, c in zip(acc, tangential, centripetal))
