"""!
Implements Forward and Inverse kinematics with DH parameters and product of exponentials

TODO: Here is where you will write all of your kinematics functions
There are some functions to start with, you may need to implement a few more
"""

import numpy as np
from numpy import cos, sin, tan, sqrt
from scipy.spatial.transform import Rotation as R
# expm is a matrix exponential function
from scipy.linalg import expm
from math import atan2, acos, atan, pi
from itertools import chain


def clamp(angle):
    """!
    @brief      Clamp angles between (-pi, pi]

    @param      angle  The angle

    @return     Clamped angle
    """
    while angle > np.pi:
        angle -= 2 * np.pi
    while angle <= -np.pi:
        angle += 2 * np.pi
    return angle

def checkJoint(pose):

    if (pose[1] > 1.8) or (pose[1] < -1.7):
        return False
    if (pose[2] > 1.72) or (pose[2] < -1.8):
        return False
    if (pose[3] > 2.28) or (pose[3] < -1.76):
        return False
    
    for i in range(5):
        clamp(pose[i]) 
        
    return True


def FK_dh(dh_params, joint_angles, link):
    """!
    @brief      Get the 4x4 transformation matrix from link to world

                TODO: implement this function

                Calculate forward kinematics for rexarm using DH convention

                return a transformation matrix representing the pose of the desired link

                note: phi is the euler angle about the y-axis in the base frame

    @param      dh_params     The dh parameters as a 2D list each row represents a link and has the format [a, alpha, d,
                              theta]
    @param      joint_angles  The joint angles of the links
    @param      link          The link to transform from

    @return     a transformation matrix representing the pose of the desired link
    """
    H = np.eye(4)

    Ai = [H, H, H, H, H]

    for i, dh_param in enumerate(dh_params):
        Ai[i] = get_transform_from_dh(dh_param[0], dh_param[1], dh_param[2], (dh_param[3] + joint_angles[i]))
    #     print(joint_angles[i])

    # print('end', '/n')

    for i in range(link):
        H = np.matmul(H, Ai[i])


    return H


def get_transform_from_dh(a, alpha, d, theta):
    """!
    @brief      Gets the transformation matrix T from dh parameters.

    TODO: Find the T matrix from a row of a DH table

    @param      a      a meters
    @param      alpha  alpha radians
    @param      d      d meters
    @param      theta  theta radians

    @return     The 4x4 transformation matrix.
    """

    Ai = np.array([[cos(theta), -sin(theta)*cos(alpha), sin(theta)*sin(alpha), a*cos(theta)],
                    [sin(theta), cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta)],
                    [0, sin(alpha), cos(alpha), d],
                    [0, 0, 0, 1]])

    return Ai


def get_euler_angles_from_T(T):
    """!
    @brief      Gets the euler angles from a transformation matrix.

                TODO: Implement this function return the 3 Euler angles from a 4x4 transformation matrix T
                If you like, add an argument to specify the Euler angles used (xyx, zyz, etc.)

    @param      T     transformation matrix

    @return     The euler angles from T.
    """

    rotation_matrix = T[:3,:3]

    rotation = R.from_matrix(rotation_matrix)

    euler_angles_rad = rotation.as_euler('zyz')
    # euler_angles_degree = rotation.as_euler('xyz', degrees = True)

    return euler_angles_rad


def get_pose_from_T(T):
    """!
    @brief      Gets the pose from T.

                TODO: implement this function return the 6DOF pose vector from a 4x4 transformation matrix T

    @param      T     transformation matrix

    @return     The pose vector from T.
    """

    xyz_vector = np.array([T[0][3], T[1][3], T[2][3]]) # x y z

    euler_angles = get_euler_angles_from_T(T)

    pose = np.concatenate((xyz_vector, euler_angles))

    return pose


def FK_pox(joint_angles, m_mat, s_lst):
    """!
    @brief      Get a  representing the pose of the desired link

                TODO: implement this function, Calculate forward kinematics for rexarm using product of exponential
                formulation return a 4x4 homogeneous matrix representing the pose of the desired link

    @param      joint_angles  The joint angles
                m_mat         The M matrix
                s_lst         List of screw vectors

    @return     a 4x4 homogeneous matrix representing the pose of the desired link
    """
    pass


def to_s_matrix(w, v):
    """!
    @brief      Convert to s matrix.

    TODO: implement this function
    Find the [s] matrix for the POX method e^([s]*theta)

    @param      w     { parameter_description }
    @param      v     { parameter_description }

    @return     { description_of_the_return_value }
    """
    pass

def IK_elbowDown_one(dh_params, pose, angle):

    # Define links
    l1 = dh_params[0, 2]
    l2 = dh_params[1, 0]
    l3 = dh_params[2, 0]
    l4 = dh_params[4, 2]


    # Get target xyz
    x = pose[0,0]
    y = pose[1,0]
    z = pose[2,0]

    # Define pitch as PI, make the elbow down
    pitch = pi
    theta = atan2(x, y)



    # Calculate xyz at fourth joint
    xc = x
    yc = y
    zc = z + l4

    # Calculate r, c and base angle beta
    r = sqrt(xc**2 + yc**2)
    s = zc - l1
    beta = atan2(50, 200)

    valid = True

    try:

        # Calculate theta2 and theta3
        theta3 = pi - acos((l2*l2 + l3*l3 - r*r - s*s)/(2*l2*l3))
        theta2 = pi/2 - (atan2(s, r) + atan2(l3*sin(theta3), (l2 + l3*cos(theta3))))

        # Update all the theta
        theta1 = -theta
        theta4 = pi - (theta2 + theta3)
        theta3 = - (pi/2 - beta - theta3)
        theta2 = theta2 - beta

        # Calculate the last joint angle to match block orientation, start from pi/2
        theta5 = theta1 + (angle/180) * pi
        
        if abs(theta5) > m.pi/2:
            theta5 = theta1 

        pose = [theta1, theta2, theta3, theta4, theta5]

        valid = checkJoint(pose)

    except:

        valid = False
        pose = [0, 0, 0, 0, 0]

    return [valid, pose]

def IK_elbowHorizontal_one(dh_params, pose):

    # Get target xyz
    x = pose[0,0]
    y = pose[1,0]
    z = pose[2,0]

    l1 = dh_params[0, 2]
    l2 = dh_params[1, 0]
    l3 = dh_params[2, 0]
    l4 = dh_params[4, 2]

    # Define pitch as PI, make the elbow down
    pitch = 0
    theta = atan2(x, y)

    # Calculate xyz at fourth joint
    xc = x - l4 * sin(theta)
    yc = y - l4 * cos(theta)
    zc = z

    r = sqrt(xc**2 + yc**2)
    s = zc - l1
    beta = atan2(50, 200)

    valid = True

    try:

        # Calculate theta2 and theta3
        theta3 = pi - acos((l2*l2 + l3*l3 - r*r - s*s)/(2*l2*l3))
        theta2 = pi/2 - (atan2(s, r) + atan2(l3*sin(theta3), (l2 + l3*cos(theta3))))

        # Update all the theta
        theta1 = -theta
        theta4 = pi/2 - (theta2 + theta3)
        theta3 = - (pi/2 - beta - theta3)
        theta2 = theta2 - beta
        theta5 = 0

        pose = [theta1, theta2, theta3, theta4, theta5]

        valid = checkJoint(pose)

    except:

        valid = False
        pose = [0, 0, 0, 0, 0]

    return [valid, pose]

def IK_general_one(dh_params, pose):

    # Get target xyz
    x = pose[0,0]
    y = pose[1,0]
    z = pose[2,0]

    # Define pitch as PI, make the elbow down
    # pitch = pose[4,0] - 1.68 # Get the difference of pitch, start from 1.68 or some value
    pitch = pi/4
    theta = atan2(x, y)

    l1 = dh_params[0, 2]
    l2 = dh_params[1, 0]
    l3 = dh_params[2, 0]
    l4 = dh_params[4, 2]

    # Calculate xyz at fourth joint
    xc = x - l4 * cos(pitch) * sin(theta)
    yc = y - l4 * cos(pitch) * cos(theta)
    zc = z + (l4 * cos(pitch))

    r = sqrt(xc**2 + yc**2)
    s = zc - l1
    beta = atan2(50, 200)

    valid = True

    try:
        theta3 = pi - acos((l2*l2 + l3*l3 - r*r - s*s)/(2*l2*l3))
        theta2 = pi/2 - (atan2(s, r) + atan2(l3*sin(theta3), (l2 + l3*cos(theta3))))

        theta1 = -theta
        theta4 = 3*pi/4 - (theta2 + theta3)
        theta3 = - (pi/2 - beta - theta3)
        theta2 = theta2 - beta
        # theta5 = ((90 - angle)*pi/180) + pi/2
        theta5 = 0

        pose = [theta1, theta2, theta3, theta4, theta5]

        # valid = checkJoint(pose)

    except:
        valid = False

        pose = [0, 0, 0, 0, 0]

    return [valid, pose]


def IK_geometric(dh_params, pose, angle):
    """!
    @brief      Get all possible joint configs that produce the pose.

                TODO: Convert a desired end-effector pose vector as np.array to joint angles

    @param      dh_params  The dh parameters
    @param      pose       The desired pose vector as np.array 

    @return     All four possible joint configurations in a numpy array 4x4 where each row is one possible joint
                configuration
    """
    solutionOne = IK_elbowDown_one(dh_params, pose, angle)
    solutionTwo = IK_general_one(dh_params, pose)
    solutionThree = IK_elbowHorizontal_one(dh_params, pose)

    # solutions = [solutionTwo, solutionThree]

    solutions = [solutionOne, solutionTwo, solutionThree]

    print(solutions)

    valid = False

    for i, solution in enumerate(solutions):
        if solution[0] == True:
            endpoint = solution[1]
            valid = True
            print(i)
            print(endpoint)
            break


    if valid == False:
        print('no solution!!')
        return [0,0,0,0,0]
    

    return endpoint

