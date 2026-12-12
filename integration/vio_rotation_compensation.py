"""Gyro-predicted rotation CURVATURE removed from the previous frame (input compensation).

A downward camera that rotates by w*dt about an image axis moves a pixel at x from the
centre by w*dt*(f + x^2/f) (plus w*dt*x*y/f across). The pinned frontend (vio_frontend,
unmodified) and the distributed audit fit a similarity (estimateAffinePartial2D) and
subtract the uniform fx*gyro part afterwards; the x^2/f, xy/f, y^2/f part cannot be
represented by a similarity. On the 75 deg camera a 20 deg/s roll then left RANSAC
inliers only in a band: the audit rejected the frame ('ambiguous spatial support',
rog 20261212-ttrk1/-tcpu1/-tcs1) and the frontend centre flow was biased by ~2 px
across the roll axis ('flow inconsistent with IMU prediction', 20261212-tfx3 t 66.3).

compensate_rotation() warps the previous frame by H = T^-1 K R K^-1: the rotation
homography minus its uniform centre shift T. The centre is a fixed point, so the centre
flow, the fx*gyro subtraction and every threshold are unchanged; the pair left for the
fit differs only by translation, in-plane rotation and scale. Same pattern and borders
as vio_scale_compensation.compensate_previous. Axis convention of the frontend: centre
flow = fx*[gyro[0], gyro[1]] (frame x = body right, frame y = body back).
"""
import math


def curvature_homography(shape, gyro, fx, dt):
    """3x3 homography (numpy) that applies only the non-uniform part of the rotation."""
    import numpy as np
    h, w = shape[:2]
    cx, cy = w/2., h/2.
    ay, ax = float(gyro[0])*dt, -float(gyro[1])*dt     # about image y (u), about image x (v)
    cyr, syr, cxr, sxr = math.cos(ay), math.sin(ay), math.cos(ax), math.sin(ax)
    r = np.array([[1, 0, 0], [0, cxr, -sxr], [0, sxr, cxr]])@np.array([[cyr, 0, syr], [0, 1, 0], [-syr, 0, cyr]])
    k = np.array([[fx, 0, cx], [0, fx, cy], [0, 0, 1.]])
    rot = k@r@np.linalg.inv(k)
    c = rot@[cx, cy, 1.]
    shift = np.array([[1, 0, cx-c[0]/c[2]], [0, 1, cy-c[1]/c[2]], [0, 0, 1.]])   # centre back to the centre
    return shift@rot


def active(gyro, dt):
    """True when compensate_rotation changes the frame."""
    return (gyro is not None and dt > 0 and
            (abs(float(gyro[0]))*dt >= 1e-6 or abs(float(gyro[1]))*dt >= 1e-6))


def to_uncompensated(points, shape, gyro, fx, dt):
    """Points of the compensated frame mapped back through the inverse homography (Nx2).

    The audit judges spatial support where features are in the REAL previous frame; without
    this the curvature warp stretches the support (span +3 % at 20 deg/s, +11 % at 60 deg/s).
    """
    if not active(gyro, dt) or len(points) == 0:
        return points
    import cv2
    import numpy as np
    inverse = np.linalg.inv(curvature_homography(shape, gyro, fx, dt))
    return cv2.perspectiveTransform(np.asarray(points, np.float64).reshape(-1, 1, 2), inverse).reshape(-1, 2)


def compensate_rotation(previous, gyro, fx, dt):
    """previous warped by curvature_homography; unchanged when there is nothing to do."""
    if previous is None or not active(gyro, dt):
        return previous
    import cv2
    m = curvature_homography(previous.shape, gyro, fx, dt)
    return cv2.warpPerspective(previous, m, (previous.shape[1], previous.shape[0]),
                               flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
