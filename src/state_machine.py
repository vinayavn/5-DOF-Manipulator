"""!
The state machine that implements the logic.
"""
from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
import time
import numpy as np
import rclpy
import cv2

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


    """Functions run for each state"""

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

        """TODO Perform camera calibration routine here"""
        
        self.status_message = "Calibration - Beginning Calibration"
        
        # homography part
        tags = self.camera.tag_detections # msg.detections ? 
        src_pts = np.array([])
        
        for tag in tags:
            src_pts = np.append(src_pts,[int(tag.centre.x), int(tag.centre.y)])
            if src_pts.size > 7: # use four points
                break
            
        print(src_pts)
        src_pts=src_pts.reshape((4,2))
            
        dest_pts = np.array([[390,535],[890,535],[890,235],[390,235]])
        self.camera.homography_matrix = cv2.findHomography(src_pts, dest_pts, 0)[0]
        
        ######### extrinsic matrix part  #########
        # 3D object points at world frame
        centers = [[-250, -25], [250, -25], [250, 275], [-250, 275]]
        objectPoints = []

        for center in centers:
            x, y = center
            objectPoints.append([x - 12.5, y - 12.5, 0])
            objectPoints.append([x + 12.5, y - 12.5, 0])
            objectPoints.append([x + 12.5, y + 12.5, 0])
            objectPoints.append([x - 12.5, y + 12.5, 0])
            
        objectPoints = np.array(objectPoints, dtype = np.float64).reshape(16,3)   
        print(f'objectPoints: {objectPoints}')
              
        # 2D point at pixel 
        imagePoints = []
        
        for detect in self.camera.tag_detections:
            for i in range(4):
                x = detect.corners[i].x
                y = detect.corners[i].y
                imagePoints.append([x, y])       
        
        imagePoints = np.array(imagePoints, dtype = np.float64).reshape(16,2)
        print(f'imagePoints: {imagePoints}')
        
        # intrinsic matrix 
        cameraMatrix = np.array([[908.387912, 0, 658.42046],
                                 [0, 905.6369, 366.998088],
                                 [0, 0 ,1]])
        
        # ditortion parameter
        distCoeffs = np.array([0.16670209169387817, -0.5199400186538696,
                               -0.0008468938758596778, 0.00131043151486665, 0.4870024621486664])
        
        _, rvec, tvec = cv2.solvePnP(objectPoints, imagePoints, cameraMatrix, distCoeffs)
        R, _ = cv2.Rodrigues(rvec)
        
        # extrinsic matrix 
        e_matrix = np.zeros((4,4))
        e_matrix[0:3, 0:3] = R   
        e_matrix[0:3, 3:4] = tvec
        e_matrix[-1][-1] = 1

        self.camera.extrinsic_matrix = e_matrix
        # --------------------------------------------------------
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