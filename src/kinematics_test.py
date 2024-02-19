"""!
Implements Forward and Inverse kinematics with DH parametrs and product of exponentials

TODO: Here is where you will write all of your kinematics functions
There are some functions to start with, you may need to implement a few more
"""

import numpy as np
# expm is a matrix exponential function
from scipy.linalg import expm
from scipy.spatial.transform import Rotation as R
import math as m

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
    T = np.eye(4)
    
    for i in range(link):
        a, alpha, d, theta = dh_params[i]
        theta += joint_angles[i]
        T_link = get_transform_from_dh(a, alpha, d, theta)
        T = np.matmul(T, T_link)
        
    return T
    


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
    t1 = np.array([[np.cos(theta), -np.sin(theta), 0, 0],
                   [np.sin(theta), np.cos(theta), 0, 0],
                   [0, 0, 1, d],
                   [0, 0, 0, 1]])
    
    t2 = np.array([[1, 0, 0, a],
                   [0, np.cos(alpha), -np.sin(alpha),0],
                   [0, np.sin(alpha), np.cos(alpha), 0],
                   [0, 0, 0, 1]])
    
    t = np.matmul(t1, t2) 
    
    return t


def get_euler_angles_from_T(T):
    """!
    @brief      Gets the euler angles from a transformation matrix.

                TODO: Implement this function return the 3 Euler angles from a 4x4 transformation matrix T
                If you like, add an argument to specify the Euler angles used (xyx, zyz, etc.)

    @param      T     transformation matrix

    @return     The euler angles from T.
    """
    r = R.from_matrix(T[:3,:3])
    euler_angles = r.as_euler('ZYZ', degrees=False)

    return euler_angles


def get_pose_from_T(T):
    """!
    @brief      Gets the pose from T.

                TODO: implement this function return the 6DOF pose vector from a 4x4 transformation matrix T

    @param      T     transformation matrix

    @return     The pose vector from T.
    """
    position = T[0:3, 3]
    euler_angles = get_euler_angles_from_T(T)
    pose = np.concatenate((position, euler_angles))
    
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


def IK_geometric(pose):
    """!
    @brief      Get all possible joint configs that produce the pose.

                TODO: Convert a desired end-effector pose vector as np.array to joint angles

    @param      dh_params  The dh parameters
    @param      pose       The desired pose vector as np.array 

    @return     All four possible joint configurations in a numpy array 4x4 where each row is one possible joint
                configuration
    """
    joint_angles = np.array([])
    
    # Robot parameters
    l1, l2, l3, l4 = 103.91, 205.73, 200, 174.15
    beta = m.atan2(50, 200)
    xt, yt, zt = pose[0], pose[1], pose[2]
    xc, yc, zc = xt, yt, (zt + l4) # wrist joint position
    
    try:
        # joint angle 1
        theta1 = -m.atan2(xc, yc)
        # joint angle 3
        r = m.sqrt(xc**2 + yc**2)
        s = zc - l1
        theta3_temp1 = m.pi - m.acos((l2**2 + l3**2 - r**2 - s**2)/(2*l2*l3))
        theta3 = - (m.pi/2 - beta - theta3_temp1)
        # joint angle 2
        theta2_temp1 = m.pi/2 - (m.atan(s/r) + m.atan(l3 * m.sin(theta3_temp1)/(l2 + l3 * m.cos(theta3_temp1))))
        theta2 = theta2_temp1 - beta
        # joint angle 4
        theta4 = m.pi - (theta2_temp1 + theta3_temp1)
        # joint angle 5
        theta5 = 0 # make this to zero for now
        
        joint_angles = np.array([theta1, theta2, theta3, theta4, theta5])
        
    except Exception as e:
        
        print(f"Not reachable position with error: {e}")
    
    return joint_angles


def IK_geometric_down(pose, angle):
    joint_angles = np.array([])
    
    # Robot parameters
    l1, l2, l3, l4 = 103.91, 205.73, 200, 174.15
    beta = m.atan2(50, 200)
    xt, yt, zt = pose[0], pose[1], pose[2]
    xc, yc, zc = xt, yt, (zt + l4) 
    
    try:
        # joint angle 1
        theta1 = -m.atan2(xc, yc)
        # joint angle 3
        r = m.sqrt(xc**2 + yc**2)
        s = zc - l1
        theta3_temp1 = m.pi - m.acos((l2**2 + l3**2 - r**2 - s**2)/(2*l2*l3))
        theta3 = - (m.pi/2 - beta - theta3_temp1)
        # joint angle 2
        theta2_temp1 = m.pi/2 - (m.atan2(s, r) + m.atan2(l3 * m.sin(theta3_temp1), (l2 + l3 * m.cos(theta3_temp1))))
        theta2 = theta2_temp1 - beta
        # joint angle 4
        theta4 = m.pi - (theta2_temp1 + theta3_temp1)
        # joint angle 5
        theta5 = theta1 + (angle/180) * m.pi
        
        if abs(theta1) > m.pi/2:
            theta5 = theta1
        
        joint_angles = np.array([theta1, theta2, theta3, theta4, theta5])
        
    except Exception as e:
        
        print(f"Not reachable position with error: {e}")

    return joint_angles

def IK_geometric_horizontal(pose):
    joint_angles = np.array([])
    
    # Robot parameters
    l1, l2, l3, l4 = 103.91, 205.73, 200, 174.15
    beta = m.atan2(50, 200)
    xt, yt, zt = pose[0], pose[1], pose[2]
   
    theta = m.atan2(xt, yt)
    xc, yc, zc = (xt - l4*m.sin(theta)), (yt - l4 * m.cos(theta)), zt 

    
    r = m.sqrt(xc**2 + yc**2)
    s = zc - l1
    
    try:
        # joint angle 1
        theta1 = -m.atan2(xc, yc)
        # joint angle 3
        theta3_temp1 = m.pi - m.acos((l2**2 + l3**2 - r**2 - s**2)/(2*l2*l3))
        theta3 = - (m.pi/2 - beta - theta3_temp1)
        # joint angle 2
        theta2_temp1 = m.pi/2 - (m.atan2(s,r) + m.atan2(l3 * m.sin(theta3_temp1)/(l2 + l3 * m.cos(theta3_temp1))))
        theta2 = theta2_temp1 - beta
        # joint angle 4
        theta4 = m.pi/2 - (theta2_temp1 + theta3_temp1)
        # joint angle 5
        theta5 = 0
        
        joint_angles = np.array([theta1, theta2, theta3, theta4, theta5])
        
    except Exception as e:
        
        print(f"Not reachable position with error: {e}")

    return joint_angles
    
def IK_geometric3(pose, angle):
    # Robot parameters
    l1, l2, l3, l4 = 103.91, 205.73, 200, 174.15
    beta = m.atan2(50, 200)
    xt, yt, zt = pose[0], pose[1], pose[2]

    try:
        # First approach calculations
        xc, yc, zc = xt, yt, (zt + l4)
        theta1 = -m.atan2(xc, yc)
        r = m.sqrt(xc**2 + yc**2)
        s = zc - l1
        theta3_temp1 = m.pi - m.acos((l2**2 + l3**2 - r**2 - s**2) / (2 * l2 * l3))
        theta3 = -(m.pi / 2 - beta - theta3_temp1)
        theta2_temp1 = m.pi / 2 - (m.atan2(s, r) + m.atan2(l3 * m.sin(theta3_temp1), (l2 + l3 * m.cos(theta3_temp1))))
        theta2 = theta2_temp1 - beta
        theta4 = m.pi - (theta2_temp1 + theta3_temp1)
        theta5 = theta1 + (angle / 180) * m.pi

        if abs(theta1) > m.pi / 2:
            theta5 = theta1
        joint_angles = np.array([theta1, theta2, theta3, theta4, theta5])
    except Exception as e1:
        try:
            # Second approach calculations
            theta = m.atan2(xt, yt)
            xc, yc, zc = (xt - l4 * m.sin(theta)), (yt - l4 * m.cos(theta)), zt
            r = m.sqrt(xc**2 + yc**2)
            s = zc - l1
            theta3_temp1 = m.pi - m.acos((l2**2 + l3**2 - r**2 - s**2) / (2 * l2 * l3))
            theta3 = -(m.pi / 2 - beta - theta3_temp1)
            theta2_temp1 = m.pi / 2 - (m.atan2(s, r) + m.atan2(l3 * m.sin(theta3_temp1), (l2 + l3 * m.cos(theta3_temp1))))
            theta2 = theta2_temp1 - beta
            theta4 = m.pi / 2 - (theta2_temp1 + theta3_temp1)
            theta5 = 0

            joint_angles = np.array([theta1, theta2, theta3, theta4, theta5])
        except Exception as e2:
            print(f"Not reachable position with errors: {e1}, {e2}")
            joint_angles = np.array([])

    return joint_angles
        
        
        
        
        
        
        
        
   
    
    
    
    
    
    
        
        
        
    return joint_angles
        
    
    
    
    
    
    
    
    
    
    
    
    
    
    
    




if __name__ == "__main__":
    dh_params = np.array([[0.0,1.5708,103.91,4.7123],
                          [205.73,0.0,0.0,1.8158],
                          [200.0,0.0,0.0,1.3258],
                          [0.0,1.5708,0.0,1.5708],
                          [0.0,0.0,174.15,0.0]])
    
    pose = np.array([6.77, 313.89, 34.74, (88.76*np.pi)/180, (92.20*np.pi)/180, (3.25*np.pi)/180])
    print(pose)
    
    joint_angles = IK_geometric2(pose)
    print((joint_angles * 180.0) /np.pi)
    
    T = FK_dh(dh_params, joint_angles, link = 5)
    pose2 = get_pose_from_T(T)  
    print(pose2)