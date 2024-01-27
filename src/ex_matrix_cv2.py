import cv2
import numpy as np
from camera import *


"""Theoretically, solvePnP requires at least 4 non-coplanar points to reliably 
   solve rotation and translation vectors. If the points are coplanar, at least 5 points are required.

   In practice, using more points (say 6 to 12) usually gives better results, 
   especially in the presence of noise and measurement error
"""
# - 3D points at world frame
centers = [[-250, -25], [250, -25], [250, 275], [-250, 275]]
objectPoints = []

for center in centers:
    x, y = center
    objectPoints.append([x - 12.5, y - 12.5])
    objectPoints.append([x + 12.5, y - 12.5])
    objectPoints.append([x + 12.5, y + 12.5])
    objectPoints.append([x - 12.5, y + 12.5])
    
objectPoints = np.array(objectPoints).reshape(16, 2)


# - 2D point at pixel frame
imagePoints = []
camera = Camera()

for detect in camera.tag_detections:
    for i in range(4):
        imagePoints.append(detect.corners[i].x)
        imagePoints.append(detect.corners[i].y)

imagePoints = np.array(imagePoints).reshape(16, 2)   
print(imagePoints)

# - intrinsic matrix
cameraMatrix = np.array([[908.387912, 0, 658.42046],
                         [0, 905.6369, 366.998088],
                         [0, 0 ,1]])

# - ditortion parameter
distCoeffs = np.array([
        0.16670209169387817,
        -0.5199400186538696,
        -0.0008468938758596778,
        0.00131043151486665,
        0.4870024621486664,
    ])

# solve rotation and translation
isTrue, rvec, tvec = cv2.solvePnP(objectPoints, imagePoints, cameraMatrix, distCoeffs)

if isTrue:
    R, _ = cv2.Rodrigues(rvec)
else:
    print('Failed!')   

e_matrix = np.zeros((4,4))
e_matrix[0:3, 0:3] = R   
e_matrix[0:3, 3] = tvec
e_matrix[-1][-1] = 1
    
print(f"e_matrix: {e_matrix}")
    



