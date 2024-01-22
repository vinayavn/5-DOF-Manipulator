import cv2
import numpy as np

"""Theoretically, solvePnP requires at least 4 non-coplanar points to reliably 
   solve rotation and translation vectors. If the points are coplanar, at least 5 points are required.

   In practice, using more points (say 6 to 12) usually gives better results, 
   especially in the presence of noise and measurement error
"""
# Test data (at least five data set)
# - 3D points at world frame
objectPoints = np.array(
    [[0, 0, 0], [0, 175, 0], [-300, -75, 0], [300, -75, 0], [300, 325, 0], [0, 125, 0]]
)
# - 2D point at pixel frame
imagePoints = np.array(
    [[u1, v1], [u2, v2], [u1, v1], [u2, v2], [u1, v1], [u2, v2]]
)

# intrinsic matrix
cameraMatrix = np.array(
    [
        [902.187744140625, 0, 662.3499755859375],
        [0.0, 902.391357421875, 372.2278747558594],
        [0.0, 0.0, 1.0],
    ]
)

# ditortion parameter
distCoeffs = np.array(
    [
        0.16670209169387817,
        -0.5199400186538696,
        -0.0008468938758596778,
        0.00131043151486665,
        0.4870024621486664,
    ]
)

# solve rotation and translation
retval, rvec, tvec = cv2.solvePnP(objectPoints, imagePoints, cameraMatrix, distCoeffs)
R, _ = cv2.Rodrigues(rvec)

print(f"R: {R}")
print(f"P: {tvec}")

# To find the 3D coordinates of a new point in world space (e.g. mouse point in image)
# Use the obtained rotation and translation vectors for projection.
