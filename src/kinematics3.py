def IK_geometric(pose, wrist_angle):
    """!
    @brief      Get all possible joint configs that produce the pose.

                TODO: Convert a desired end-effector pose vector as np.array to joint angles

    @param      dh_params  The dh parameters
    @param      pose       The desired pose vector as np.array 

    @return     All four possible joint configurations in a numpy array 4x4 where each row is one possible joint
                configuration
    """
    # data from DH table
    beta = atan2(50, 200)
    l1 = 103.91
    l2 = 205.73
    l3 = 200
    l4 = 174.15
    wrist_angle_90grap = 0
    if wrist_angle == 1:
        wrist_angle_90grap = 1
        wrist_angle = np.pi/2

    # block position
    x_block = pose[0]
    y_block = pose[1]
    z_block = pose[2]
    block_angle = pose[3]

    # joint angle before the wrist
    joint_angle1 = atan2(-x_block, y_block)

    # wrist joint
    x_c = x_block + l4 * np.cos(wrist_angle) * np.sin(joint_angle1)
    y_c = y_block - l4 * np.cos(wrist_angle) * np.cos(joint_angle1)
    z_c = pose[2] + l4 * np.sin(wrist_angle)

    joint_angle3_cal1 = l2 ** 2 + l3 ** 2 - (l1 - z_c) ** 2 - (x_c/-np.sin(joint_angle1)) ** 2
    joint_angle3_cal2 = 2 * l2 * l3
    joint_angle3 = beta + asin(joint_angle3_cal1/joint_angle3_cal2)

    joint_angle2_cal1 = l1 - z_c + l2 * np.cos(beta) - l3 * np.sin(joint_angle3)
    joint_angle2_cal2 = l2 * np.sin(beta) + l3 * np.cos(joint_angle3)
    joint_angle2 = atan2(joint_angle2_cal1, joint_angle2_cal2)

    # joint angle after the wrist
    joint_angle4 = wrist_angle - joint_angle2 - joint_angle3
    # joint_angle5 = block_angle
    if wrist_angle_90grap == 1:
        joint_angle5 = joint_angle1 + block_angle
    else:
        joint_angle5 = 0
    # joint_angle5 = joint_angle1 + block_angle

    joint_configuration = [joint_angle1, joint_angle2, joint_angle3, joint_angle4, joint_angle5]
    return joint_configuration



# def IK_geometric(dh_params, pose):
#     """!
#     @brief      Get all possible joint configs that produce the pose.

#                 TODO: Convert a desired end-effector pose vector as np.array to joint angles

#     @param      dh_params  The dh parameters
#     @param      pose       The desired pose vector as np.array 

#     @return     All four possible joint configurations in a numpy array 4x4 where each row is one possible joint
#                 configuration
#     """
#     pass