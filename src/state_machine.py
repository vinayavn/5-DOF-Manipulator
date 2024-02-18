"""!
The state machine that implements the logic.
"""
from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
import time
import numpy as np
import rclpy
import cv2
from kinematics import * 

class StateMachine():
    """!
    @brief      This class describes a state machine.

                TODO: Add states and state functions to this class to implement all of the required logic for the armlab
    """

    def __init__(self, rxarm, camera):
        """!
        @brief      Constructs a new instance.

        @param      rxarm   The rxarm
        @param      planner  The planner
        @param      camera   The camera
        """
        self.rxarm = rxarm
        self.camera = camera
        self.status_message = "State: Idle"
        self.current_state = "idle"
        self.next_state = "idle"
        self.waypoints = [
            [-np.pi/2,       -0.5,      -0.3,          0.0,        0.0],
            [0.75*-np.pi/2,   0.5,       0.3,     -np.pi/3,    np.pi/2],
            [0.5*-np.pi/2,   -0.5,      -0.3,      np.pi/2,        0.0],
            [0.25*-np.pi/2,   0.5,       0.3,     -np.pi/3,    np.pi/2],
            [0.0,             0.0,       0.0,          0.0,        0.0],
            [0.25*np.pi/2,   -0.5,      -0.3,          0.0,    np.pi/2],
            [0.5*np.pi/2,     0.5,       0.3,     -np.pi/3,        0.0],
            [0.75*np.pi/2,   -0.5,      -0.3,          0.0,    np.pi/2],
            [np.pi/2,         0.5,       0.3,     -np.pi/3,        0.0],
            [0.0,             0.0,       0.0,          0.0,        0.0]]
        self.recording=[]
        self.gripper_state_recording = []

    def set_next_state(self, state):
        """!
        @brief      Sets the next state.

            This is in a different thread than run so we do nothing here and let run handle it on the next iteration.

        @param      state  a string representing the next state.
        """
        self.next_state = state

    def run(self):
        """!
        @brief      Run the logic for the next state

                    This is run in its own thread.

                    TODO: Add states and funcitons as needed.
        """
        if self.next_state == "initialize_rxarm":
            self.initialize_rxarm()

        if self.next_state == "idle":
            self.idle()

        if self.next_state == "estop":
            self.estop()

        if self.next_state == "execute":
            self.execute()

        if self.next_state == "calibrate":
            self.calibrate()

        if self.next_state == "detect":
            self.detect()

        if self.next_state == "manual":
            self.manual()

        if self.next_state == "record":
            self.record()    

        if self.next_state == "playback":
            self.playback()
            
        if self.next_state == "clear":
            self.clear()
            
        if self.next_state == "sort":
            self.pick_and_sort()
            
        if self.next_state == "stack":
            self.pick_and_stack()
        
    """Functions run for each state"""
    # Event 1
    def pick_and_sort(self):
        if self.camera.cameraCalibrated == True:
            print("I'm in the pick and sort!!")
            
            blocks = self.camera.block_detections
            count_s = 0
            count_l = 0
            
            for i, block in enumerate(blocks):
                area = block[i][3]
                block_pos = block[i][0]
                x, y, z = block_pos 
                
                # sorting small blocks
                if area < 1000 and y > 0: # the small blocks are in postive side 
                    print("Small block now!!!")
                    
                    block_joint_angle1 = IK_geometric(np.array([x, y, z + 50]))
                    block_joint_angle2 = IK_geometric(block_pos)
                    des_joint_angle1 = IK_geometric(np.array([(-75 - 50*count_s), -75, 70]))
                    des_joint_angle2 = IK_geometric(np.array([(-75 - 50*count_s), -75, 20]))
                    count_s += 1
                    
                    # grap the small block
                    self.rxarm.set_positions(block_joint_angle1)
                    time.sleep(3)
                    self.rxarm.set_positions(block_joint_angle2)
                    time.sleep(3)
                    self.rxarm.set_closed()
                    
                    # place the small block
                    time.sleep(3)
                    self.rxarm.set_positions(des_joint_angle1)
                    time.sleep(3)
                    self.rxarm.set_positions(des_joint_angle2)
                    self.rxarm.set_open()
                    self.rxarm.set_positions(des_joint_angle1)
                    
  
                # sorting large blocks
                elif area >= 1000 and y > 0: # the large blocks are in positive side
                    
                    print("Large block now!!!")
                    block_joint_angle1 = IK_geometric(np.array([x, y, z + 50]))
                    block_joint_angle2 = IK_geometric(block_pos)
                    des_joint_angle1 = IK_geometric(np.array([(75 + 50*count_l), -75, 70]))
                    des_joint_angle2 = IK_geometric(np.array([(75 + 50*count_l), -75, 20]))
                    count_l += 1
                    
                    # grap the small block
                    self.rxarm.set_positions(block_joint_angle1)
                    time.sleep(3)
                    self.rxarm.set_positions(block_joint_angle2)
                    time.sleep(3)
                    self.rxarm.set_closed()
                    
                    # place the small block
                    time.sleep(3)
                    self.rxarm.set_positions(des_joint_angle1)
                    time.sleep(3)
                    self.rxarm.set_positions(des_joint_angle2)
                    self.rxarm.set_open()
                    self.rxarm.set_positions(des_joint_angle1)
        
            
                
            
            
            # # define the positions for sorting
            # left_point1 = np.array([-75, -75, 20])
            # left_point2 = np.array([-125, -75, 20])
            # left_point3 = np.array([-175, -75, 20])
            
            # right_point1 = np.array([75, -75, 20])
            # right_point2 = np.array([125, -75, 20])
            # right_point3 = np.array([175, -75, 20])
            
            # # calculate the joint angles for these points
            # joint_angles_left1 = IK_geometric(left_point1)
            # joint_angles_left2 = IK_geometric(left_point2)    
            # joint_angles_left3 = IK_geometric(left_point3)
        
            # joint_angles_right1 = IK_geometric(right_point1)
            # joint_angles_right2 = IK_geometric(right_point2)
            # joint_angles_right3 = IK_geometric(right_point3)
        
         
        
        
        
        
        pass
    
    
    # Event 2
    def pick_and_stack(self):
        pass
        # april tag locations
        # april_tag1=np.array([-250, -25])
        # april_tag2=np.array([250,-25])
        # april_tag3=np.array([250, 275])
        # april_tag4=np.array([-250,275])
        # if self.camera.cameraCalibrated == True:
        #         hsv_img=cv2.cvtColor(self.camera.VideoFrame, cv2.COLOR_RGB2HSV)
        #         cnt_img=self.camera.VideoFrame.copy()    
        #         #masking out robot arm base, this needs some tuning
        #         mask = np.zeros_like(hsv_img[:,:,0], dtype=np.uint8)
        #         cv2.rectangle(mask, (140,35),(1140,685), 255, cv2.FILLED)
        #         cv2.rectangle(mask, (565,385),(715,685), 0, cv2.FILLED)
            
        
    

    def manual(self):
        """!
        @brief      Manually control the rxarm
        """
        self.status_message = "State: Manual - Use sliders to control arm"
        self.current_state = "manual"

    def idle(self):
        """!
        @brief      Do nothing
        """
        self.status_message = "State: Idle - Waiting for input"
        self.current_state = "idle"

    def estop(self):
        """!
        @brief      Emergency stop disable torque.
        """
        self.status_message = "EMERGENCY STOP - Check rxarm and restart program"
        self.current_state = "estop"
        self.rxarm.disable_torque()

    def execute(self):
        """!
        @brief      Go through all waypoints
        TODO: Implement this function to execute a waypoint plan
              Make sure you respect estop signal
        """
        self.status_message = "State: Execute - Executing motion plan"
        sleep_time = 3
        
        for waypoint in self.waypoints:
        # Check if the system is in an emergency stop state
            if self.current_state == "estop":
                self.estop()
                break
            self.rxarm.set_positions(waypoint)
            time.sleep(sleep_time)

        self.next_state = "idle"

    def record(self):
        """!
        @brief      Recoderd the waypoints in ten seconds
        """
        self.status_message = "State: Record - Recording movement"
        
        # recorded waypoint and gripper at each specifc point
        current_position = self.rxarm.get_positions()
        current_gripper_state = self.rxarm.get_gripper_state() 
        self.recording.append(current_position)
        self.gripper_state_recording.append(current_gripper_state)
        
        self.next_state = "idle"

    def clear(self):
        self.recording.clear()
        self.gripper_state_recording.clear()
        self.status_message = "Cleared all recordings"

    def playback(self):
        """!
        @brief      Go through all recorded waypoints
        """
        self.status_message = "State: Playback - Executing recorded waypoints"
        playback_interval = 2  # sufficint time to play each playback
        
        for position, gripper_state in zip(self.recording, self.gripper_state_recording):
            # Check if the system is in an emergency stop state
            print(self.gripper_state_recording)
            if self.current_state == "estop":
                self.estop()
                break
            
            # Set recorded position
            self.rxarm.set_positions(position)
            
            # Set recorded gripper_state
            if gripper_state == True:
                self.rxarm.set_open()
                print("Releasing...")
            else:
                self.rxarm.set_closed()
                print("Grasping...")
                
            time.sleep(playback_interval) 

        self.next_state = "idle"    

    def calibrate(self):
        """!
        @brief      Gets the user input to perform the calibration
        """
        self.current_state = "calibrate"
        self.next_state = "idle"
            
        
        self.status_message = "Calibration - In Progress"
        
        #########  homography part ######### 
        #assembling a list of the locations of the apriltags in the image frame
        src_pts = np.array([])
        for tag in self.camera.tag_detections:
            src_pts = np.append(src_pts,[int(tag.centre.x), int(tag.centre.y)])
            if src_pts.size > 7:
                break
        src_pts=src_pts.reshape((4,2)) 
        
        #destination points are where we want those tag centers to be moved to by the homography transform
        dest_pts = np.array([[390,535],[890,535],[890,235],[390,235]])
        
        #finding homography matrix by use of the apriltag current locations and where we want them in the image frame
        self.camera.homography_matrix = cv2.findHomography(src_pts, dest_pts, 0)[0]
        
        ######### extrinsic matrix part  #########
        # 3D object points at world frame
        objectPoints = []

        #variables for changing things up when operating on the platform apriltag
        #5th tag should be located at (0,325)
        platform_tracker=0
        z=0
        for center in self.camera.tag_locations:  
            x, y = center
            #if we are operating on the 5th apriltag:
            if(platform_tracker>3):
                #height is measured at 155.7 mm
                z=153.2
                if(len(self.camera.tag_detections)<=4):
                    break
            platform_tracker+=1
            #known locations of corners of apriltags
            objectPoints.append([x - 12.5, y - 12.5, z])
            objectPoints.append([x + 12.5, y - 12.5, z])
            objectPoints.append([x + 12.5, y + 12.5, z])
            objectPoints.append([x - 12.5, y + 12.5, z])
        
        objectPoints = np.array(objectPoints)   
              
        # 2D pixel point at image frame
        imagePoints = []
        
        #now we gather a list of the image-view locations of the apriltags
        
        for tag in self.camera.tag_detections: 
            
            for i in range(4):
                x = tag.corners[i].x
                y = tag.corners[i].y
                imagePoints.append([x, y])
      
        imagePoints = np.array(imagePoints)
        
        # intrinsic matrix 
        intrinsic_matrix = self.camera.intrinsic_matrix
        # ditortion parameter
        distCoeffs = self.camera.disCoeffs

        # solvepnp - rotation matrix and translation vector of extrinsic matric
        _, rvec, tvec = cv2.solvePnP(objectPoints, imagePoints, intrinsic_matrix, distCoeffs, flags=cv2.SOLVEPNP_ITERATIVE)
        R, _ = cv2.Rodrigues(rvec) # rvec (rotation vector) -> R (rotation matrix)
        
        #assembling extrinsic matrix
        self.camera.extrinsic_matrix[:3, :3] = R
        self.camera.extrinsic_matrix[:3, 3] = tvec.ravel()
        
        self.camera.inv_extrinsic = np.linalg.inv(self.camera.extrinsic_matrix)
        
        ###### z offset plane solving ######
        #first, we grab 16 apriltag corner detections to solve our plane
        image_view=imagePoints[:16,:2]
        image_view=np.column_stack((image_view,np.ones((int(image_view.shape[0]),1)))).astype(int)
        
        #sampling depth data
        depth_vals=np.array([])
        for i in range(5): #taking several samples of depth to make plane solved for more accurate
            for j in range(image_view.shape[0]):
                depth_vals=np.append(depth_vals,self.camera.DepthFrameRaw[image_view[j,1]][image_view[j,0]])
            time.sleep(.5)
        depth_vals=np.reshape(np.transpose(depth_vals),(int(depth_vals.shape[0]/5),5),order='F')
        depth_vals=np.mean(depth_vals,axis=1)
        
        # then, we do this block of math to transform from the image frame to the world frame
        # we will use the 16 points in the world frame to define our plane
        camera_view=image_view*depth_vals.T[:,np.newaxis]
        camera_view=  np.matmul(self.camera.inv_intrinsic, camera_view.T)
        camera_view=np.append(camera_view, np.ones((1,image_view.shape[0])), axis=0)
        world_view=np.matmul(self.camera.inv_extrinsic,camera_view)
        
        # then, it's quite a simple process to solve for the plane's coefficients, and then send them 
        # to self.camera.planar_coefs to be used elsewhere
        points_to_solve=world_view[:3].T        
        
        (rows, cols) = points_to_solve.shape
        G = np.ones((rows, 3))
        G[:, 0] = points_to_solve[:, 0]  #X 
        G[:, 1] = points_to_solve[:, 1]  #Y
        Z = points_to_solve[:, 2]
        (a, b, c),_,_,_ = np.linalg.lstsq(G, Z, rcond=None)
        
        self.camera.planar_coefs=[a,b,c]
        
        self.status_message = "Calibration - Completed Calibration"
        self.camera.cameraCalibrated = True
        

    """ TODO """
    def detect(self):
        """!
        @brief      Detect the blocks
        """
        time.sleep(1)

    def initialize_rxarm(self):
        """!
        @brief      Initializes the rxarm.
        """
        self.current_state = "initialize_rxarm"
        self.status_message = "RXArm Initialized!"
        if not self.rxarm.initialize():
            print('Failed to initialize the rxarm')
            self.status_message = "State: Failed to initialize the rxarm!"
            time.sleep(5)
        self.next_state = "idle"


class StateMachineThread(QThread):
    """!
    @brief      Runs the state machine
    """
    updateStatusMessage = pyqtSignal(str)
    
    def __init__(self, state_machine, parent=None):
        """!
        @brief      Constructs a new instance.

        @param      state_machine  The state machine
        @param      parent         The parent
        """
        QThread.__init__(self, parent=parent)
        self.sm=state_machine

    def run(self):
        """!
        @brief      Update the state machine at a set rate
        """
        while True:
            self.sm.run()
            self.updateStatusMessage.emit(self.sm.status_message)
            time.sleep(0.05)