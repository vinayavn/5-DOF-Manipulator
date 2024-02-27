"""!
The state machine that implements the logic.
"""
from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
import time
import numpy as np
import rclpy
import cv2
import os
import csv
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
        self.count_s = 1
        self.count_l = 1
        self.count_sky1 = 1
        self.count_sky2 = 1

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
            
        if self.next_state == "line":
            self.line_em_up()
        
        if self.next_state == "stack_high":
            self.stack_high()
        
        if self.next_state == "sky_high":
            self.sky_high()
            
        if self.next_state == "save_img":
            self.save_img()
        
    def save_img(self):
        print("saving image!")
        
        self.camera.save_img_flag=True
        time.sleep(2)
        self.camera.save_img_flag=False
        self.next_state='idle'
    
    def pick_and_sort(self):
        if self.camera.cameraCalibrated == True:
            print("I'm in the pick and sort!!")

            # change to lock speed
            self.rxarm.moving_time = 2.0
            self.rxarm.accel_time = 1.0
            
            self.destack_move()
            time.sleep(2)
            
            self.rxarm.arm.go_to_sleep_pose()
            time.sleep(2)
            
            # back to original speeds
            self.rxarm.moving_time = 1.2
            self.rxarm.accel_time = 0.4
            time.sleep(1)
            
            blocks = self.camera.block_detections.copy()
            time.sleep(1)
            
            count_s = 0
            count_l = 0
            for block in blocks:
                block_pos = block[0]
                block_angle = block[1]
                area = block[2]
                
                x, y, z = block_pos 
                
                # sorting small blocks
                if area < 1500 and y > 0: # the small blocks are in postive side 
                    print("Small block now!!!")
                    
                    block_joint_angle11 = IK_geometric3(np.array([x, y, z + 200]), block_angle)
                    block_joint_angle31 = IK_geometric3(np.array([x, y, z + 80]), block_angle)
                    block_joint_angle21 = IK_geometric3(np.array([x, y, z - 10]), block_angle)
                    des_joint_angle11 = IK_geometric3(np.array([(-75 - 50*count_s), -75, 100]), block_angle)
                    des_joint_angle21 = IK_geometric3(np.array([(-75 - 50*count_s), -75, 20]), block_angle)
                    count_s += 1
                    
                    # grap the small block
                    self.rxarm.set_positions(block_joint_angle11)
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle31)
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle21)
                    time.sleep(1.5)
                    self.rxarm.set_closed()
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle11)
                    time.sleep(1.5)
                    
                    # place the small block
                    self.rxarm.set_positions(des_joint_angle11)
                    time.sleep(1.5)
                    self.rxarm.set_positions(des_joint_angle21)
                    time.sleep(1.5)
                    self.rxarm.set_open()
                    time.sleep(1.5)
                    self.rxarm.set_positions(des_joint_angle11) 
                    time.sleep(1.5)
  
                # sorting large blocks
                elif area >= 1500 and y > 0: # the large blocks are in positive side
                    
                    print("Large block now!!!")
                    block_joint_angle12 = IK_geometric3(np.array([x, y, z + 200]), block_angle)
                    block_joint_angle32 = IK_geometric3(np.array([x, y, z + 100]), block_angle)
                    block_joint_angle22 = IK_geometric3(np.array([x, y, z - 10]), block_angle)
                    des_joint_angle12 = IK_geometric3(np.array([(75 + 50*count_l), -75, 100]), block_angle)
                    des_joint_angle22 = IK_geometric3(np.array([(75 + 50*count_l), -75, 20]), block_angle)
                    count_l += 1
                    
                    # grap the small block
                    self.rxarm.set_positions(block_joint_angle12)
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle32)
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle22)
                    time.sleep(1.5)
                    self.rxarm.set_closed()
                    time.sleep(1.5)
                    self.rxarm.set_positions(block_joint_angle12)
                    time.sleep(1.5)
                    
                    # place the small block
                    self.rxarm.set_positions(des_joint_angle12)
                    time.sleep(1.5)
                    self.rxarm.set_positions(des_joint_angle22)
                    time.sleep(1.5)
                    self.rxarm.set_open()
                    time.sleep(1.5)
                    self.rxarm.set_positions(des_joint_angle12)
                    time.sleep(1.5)
            
            self.rxarm.set_positions(np.array([0, 0, 0, 0, 0]))   
        self.next_state='idle'
        
    def destack_move(self):
        D2R = np.pi/180
        
        print("I am in destack_move!")
        
        self.rxarm.set_positions(np.array([0, 0, 0, 0, 0])) 
        time.sleep(2)
        self.rxarm.set_positions(np.array([0, 0, 0, -80, 0])) 
        time.sleep(2)
        
        point = np.array([-110*D2R , 85*D2R , -87.71*D2R, -94.66*D2R, 0])
        self.rxarm.set_positions(point) 
        time.sleep(2)
        
        for i in range(21):
            waypoint = np.array([(-100 + i*10)*D2R, 85*D2R, -87.71*D2R, -94.66*D2R, 0])
            self.rxarm.set_positions(waypoint) 
            time.sleep(0.5)
            
              
        self.rxarm.set_positions(np.array([0, 0, 0, -80, 0])) 
        time.sleep(2)
        self.rxarm.set_positions(np.array([0, 0, 0, 0, 0])) 
        time.sleep(2)
        
  
    
    
    # Event 2
    def pick_and_stack(self):
        # time limit is 120 seconds
        # block locations are within the april tag boundary, ignore the boundary outside of it
        # april tag locations
        april_tag_locations=np.array([[-250, -25,0], [250, -35,0]])
        # each april tag locations as a numpy array
        destination1=np.array([-250, -25,0])
        destination2=np.array([250,-25,0])
        
        if self.camera.cameraCalibrated == True:
            print("Pick and Stack!!!!")
            complete=False

            self.destack_move()
            time.sleep(2)
                
            self.rxarm.arm.go_to_sleep_pose()
            time.sleep(2)
            
            blocks = self.camera.block_detections.copy()
            time.sleep(2)
            
            
            blocks=blocks[blocks[:,4].argsort()]
            
            # back to original speeds
            time.sleep(2)

            for block in blocks:
                    area = block[2]
                    block_pos = block[0]
                    x, y, z = block_pos 
                    block_angle=block[1]
                    if self.count_l>=6 and self.count_s>=6:
                        self.rxarm.set_positions(np.array([0,0,0,0,0]))
                        self.next_state='idle'
                        return

            
            # blocks = self.camera.block_detections.copy()
            # count_s = 1
            # count_l = 1

                    if 400 < area < 1500 and y>0:   
                        block_joint_angle1 = IK_geometric2(np.array([x, y, z + 150]),block_angle)
                        block_joint_angle2 = IK_geometric2(np.array([block_pos[0],block_pos[1]+4,block_pos[2]-10]),block_angle)
                        des_joint_angle1 = IK_geometric2(np.array([april_tag_locations[0][0],april_tag_locations[0][1],april_tag_locations[0][2]+27*self.count_s+15]),block_angle)
                        des_joint_angle2 = IK_geometric2(np.array([april_tag_locations[0][0],april_tag_locations[0][1],april_tag_locations[0][2]+30*(self.count_s-1)+20]),block_angle)
                        self.count_s += 1
                        
                        # grap the small block
                        self.rxarm.set_positions(block_joint_angle1)
                        time.sleep(1.5)
                        self.rxarm.set_positions(block_joint_angle2)
                        time.sleep(1.5)
                        self.rxarm.set_closed()
                        time.sleep(1.5)
                        self.rxarm.set_positions(block_joint_angle1)
                        # place the small block
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle2)
                        time.sleep(1.5)
                        self.rxarm.set_open()
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(1.5)

                        
                        # back to initial position
                        self.rxarm.set_positions([0, 0, 0, 0, 0])
                        print(self.count_s)
                    # sorting large blocks
                    elif area >= 1500 and y >0:
                        
                    
                        block_joint_angle1 = IK_geometric2(np.array([x, y, z + 150]),block_angle)
                        block_joint_angle2 = IK_geometric2(np.array([block_pos[0],block_pos[1]+8,block_pos[2]-5]),block_angle)
                        des_joint_angle1 = IK_geometric2(np.array([april_tag_locations[1][0],april_tag_locations[1][1]+20,april_tag_locations[1][2]+50*self.count_l+15]),block_angle)
                        des_joint_angle2 = IK_geometric2(np.array([april_tag_locations[1][0],april_tag_locations[1][1]+20,april_tag_locations[1][2]+50*(self.count_l-1)+25]),block_angle)
                        des_joint_angle3 = IK_geometric2(np.array([april_tag_locations[1][0],april_tag_locations[1][1]+10,april_tag_locations[1][2]+80*self.count_l]),block_angle)
                        self.count_l += 1
                        
                        # grap the large block
                        self.rxarm.set_positions(block_joint_angle1)
                        time.sleep(1.5)
                        self.rxarm.set_positions(block_joint_angle2)
                        time.sleep(1.5)
                        self.rxarm.set_closed()
                        time.sleep(1.5)
                        self.rxarm.set_positions(block_joint_angle1)
                        # place the large block
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle2)
                        time.sleep(1.5)
                        self.rxarm.set_open()
                        time.sleep(1.5)
                        self.rxarm.set_positions(des_joint_angle3)
                        time.sleep(1.5)
                        
                        # back to initial position
                        self.rxarm.set_positions([0, 0, 0, 0, 0])
                        print(self.count_l)
            self.next_state='idle'
            
    def line_em_up(self):
        if self.camera.cameraCalibrated == True:
            print("Lining 'em up!")
            complete=False
            count_s = 0
            count_l = 0
            
            self.destack_move()
            time.sleep(2)
            
            
            while not complete:
                self.rxarm.arm.go_to_sleep_pose()
                self.rxarm.set_open()
                time.sleep(2)
                blocks=self.camera.block_detections.copy()  
                time.sleep(2) 
                self.rxarm.set_positions(np.array([0,0,0,0,0]))
                time.sleep(2)
                
                #repeat=True
                # while repeat:
                #     blocks = self.camera.block_detections.copy()
                #     repeat=self.destack_check(blocks)
                
                
                         
                #sorting by order, which puts them in rainbow order
                blocks=blocks[blocks[:,4].argsort()]
                print(blocks)
                
                for block in blocks:
                    area = block[2]
                    block_pos = block[0]
                    x, y, z = block_pos 
                    theta=block[1]
                    order=block[4]
                    

                    # sorting small blocks
                    if area < 1300 and y > 0: # the small blocks are in postive side 
                        print("Small block now!!!")
                        dest_x=-125-30*order
                        dest_y=-75
                        
                        block_joint_angle1 = IK_geometric3(np.array([x, y, z + 200]),theta)
                        block_joint_angle3 = IK_geometric3(np.array([x, y, z + 100]),theta)
                        block_joint_angle2 = IK_geometric3(np.array([x, y, z -10]),theta)
                        des_joint_angle1 = IK_geometric3(np.array([dest_x, dest_y, 200]),45)
                        des_joint_angle2 = IK_geometric3(np.array([dest_x, dest_y, 20]),45)
                        
                            
                        # grap the small block
                        print(block_joint_angle1)
                        self.rxarm.set_positions(block_joint_angle1)
                        
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle3)
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle2)
                        time.sleep(2)
                        self.rxarm.set_closed()
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle1)
                        time.sleep(2)
                        
                        # place the small block
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(2)
                        self.rxarm.set_positions(des_joint_angle2)
                        time.sleep(2)
                        self.rxarm.set_open()
                        time.sleep(2)
                        self.rxarm.set_positions(des_joint_angle1) 
                        time.sleep(2)
                        
                        #move out of the way
                        self.rxarm.set_positions([0, 0, 0, 0, 0])
                        time.sleep(2)
                        
                        #see if block got placed where it was supposed to be
                        depth= self.camera.DepthFrameRaw[dest_y][dest_x]
                        world=self.camera.transform_pixel_2_world([dest_x,dest_y,depth])
                        #if there's a block at the expected position, increase count
                        if world[2]>15:
                            count_s+=1



                    # sorting large blocks
                    elif area >= 1300 and y > 0: # the large blocks are in positive side
                        print("Large block now!!!")
                        dest_x=125+40*order
                        dest_y=-75
                        block_joint_angle1 = IK_geometric3(np.array([x, y, z + 200]),theta)
                        block_joint_angle2 = IK_geometric3(np.array([x, y, z -10]),theta)
                        block_joint_angle3 = IK_geometric3(np.array([x, y, z + 100]),theta)
                        des_joint_angle1 = IK_geometric3(np.array([dest_x, dest_y, 200]),45)
                        des_joint_angle2 = IK_geometric3(np.array([dest_x, dest_y, 20]),45)
                        
                        # grap the small block
                        self.rxarm.set_positions(block_joint_angle1)
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle3)
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle2)
                        time.sleep(2)
                        self.rxarm.set_closed()
                        time.sleep(2)
                        self.rxarm.set_positions(block_joint_angle1)
                        time.sleep(2)
                        
                        # place the small block
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(2)
                        self.rxarm.set_positions(des_joint_angle2)
                        time.sleep(2)
                        self.rxarm.set_open()
                        time.sleep(2)
                        self.rxarm.set_positions(des_joint_angle1)
                        time.sleep(2)
                        
                        #move out of way
                        self.rxarm.set_positions([0,0,0,0,0])
                        time.sleep(2)
                        #see if block got placed where it was supposed to be
                        depth= self.camera.DepthFrameRaw[dest_y][dest_x]
                        world=self.camera.transform_pixel_2_world([dest_x,dest_y,depth])
                        #if there's a block at the expected position, increase count
                        if world[2]>15:
                            count_l+=1
                
                self.rxarm.arm.go_to_sleep_pose() 
                
                #complete= True when total count of placed blocks is 12
                complete=(count_l+count_s>=12)
            self.next_state='idle'
    
                
   
    
    def destack_check(self, blocks):
         #loop to check for unwanted stacks
                recheck=False
            #looks for unwanted stacks, and unstacks them if they exist
                for block in blocks:
                    print(block[0][2])
                    if block[0][2]>=45:
                        #self.destack(block[0], 0)
                        self.destack_move()
                        time.sleep(2)
                        recheck=True
                self.rxarm.arm.go_to_sleep_pose()
                time.sleep(2)        
                return recheck
    
    def destack(self, block_pos, angle = 0):
        """
        @brief     this is a function to run when an unwanted stack is detected
        """
        print("I am in the destack!!")
        
        # print(block_pos)
        block_joint_angle1=IK_geometric3(np.array([block_pos[0],block_pos[1],block_pos[2]+75]),angle)
        # print(block_joint_angle1)
        block_joint_angle2 = IK_geometric3(np.array([block_pos[0]+40,block_pos[1]+40,block_pos[2]+10]),angle)
        block_joint_angle3 = IK_geometric3(np.array([block_pos[0]-40,block_pos[1]-40,block_pos[2]+10]),angle)
        self.rxarm.set_positions(np.array([0,0,0,0,0]))
        time.sleep(2)
        self.rxarm.set_positions(block_joint_angle1)
        self.rxarm.set_closed()
        print("first move")
        time.sleep(2)
        self.rxarm.set_positions(block_joint_angle2)
        print("second move")
        time.sleep(2)
        self.rxarm.set_positions(block_joint_angle3)
        print("third move")
        time.sleep(2)
        self.rxarm.set_positions(block_joint_angle1)
        print("fourth move")
        time.sleep(2)
        self.rxarm.set_open()
        time.sleep(2)
    
    def stack_high(self):
        
        if self.camera.cameraCalibrated:
            print("I'm in the stack high!!")
            
            # define the order of the rainbow color
            rainbow = ['red', 'orange', 'yellow', 'green', 'blue', 'indigo', 'violet'] 
            
            # define the threshold for small and large blocks
            thres = 1500
            
            # define location for stacking
            location_s = np.array([-250, -25, 0])
            location_l = np.array([250, -25, 0])
            
            # Read out blocks info from detector
            blocks = self.camera.block_detections
            
            # Separate blocks into large and small based on area
            small_blocks = [block for block in blocks if block[2] < thres]
            large_blocks = [block for block in blocks if block[2] >= thres]
            
            # Sort blocks by color according to the rainbow
            small_blocks_sorted = sorted(small_blocks, key=lambda block: rainbow.index(block[3]))
            large_blocks_sorted = sorted(large_blocks, key=lambda block: rainbow.index(block[3]))
            
            # Stack blocks in separate stacks with the order of the rainbow
            self.stack_blocks(small_blocks_sorted, location_s, 'small')
            self.stack_blocks(large_blocks_sorted, location_l, 'large')
            
            # Set the robot back to the initial position
            self.rxarm.set_positions(np.array([0, 0, 0, 0, 0]))

    
    def stack_blocks(self, blocks_sorted, location, size):
            for block in blocks_sorted:
                block_pos = block[0]
                block_angle = block[1]
                x, y, z = block_pos

                #### Move to block location and grap the block
                joint_angle1 = IK_geometric3(np.array([x, y, z + 100]), block_angle)
                joint_angle2 = IK_geometric3(np.array([x, y, z - 10]), block_angle)
                
                # Move to pick up a block
                self.rxarm.set_positions(joint_angle1)
                time.sleep(2)
                self.rxarm.set_positions(joint_angle2)
                time.sleep(2)
                self.rxarm.set_closed()
                time.sleep(2)
                self.rxarm.set_positions(joint_angle1)
                time.sleep(2)

                ####  Move to the stacking location and release the block
                if size == 'large':
                    location[2] += 30
                elif size == 'small':
                    location[2] += 60

                x2, y2, z2 = location
                target_angle1 = IK_geometric3(np.array([x2, y2, z2 + 100]), 0)
                target_angle2 = IK_geometric3(np.array([x2, y2, z2 - 10]), 0)
                
                # Move to place a block
                self.rxarm.set_positions(target_angle1)  
                time.sleep(2)
                self.rxarm.set_positions(target_angle2)
                time.sleep(2)
                self.rxarm.set_open()
                time.sleep(2)
                self.rxarm.set_positions(IK_geometric3(location, block_angle))
                time.sleep(2)
                self.rxarm.set_positions(target_angle1)  
                time.sleep(2)
            self.next_state='idle'
    
    
    def sky_high(self):

            pickup_point = np.array([-250,-25,30])
            pickup_point_offset = np.array([-250,-25,100])
            destination_point = np.array([10,275,5])
            intermediate_destination = np.array([10,250,5])
            intermediate_destination_offset = np.array([10,250,30])
            midpoint = np.array([-250,-25,500]) #pickup point tallest
            midpoint2 = np.array([10,275,450]) #destination point tallest
            
            midpoint3 = np.array((-250,50,500)) #2nd stack point tallest
            
            angle = 0
            angled = 0
            anglei = 0
            block_joint_angle_pickup = IK_geometric3(pickup_point,angle)
            block_joint_angle_pickup_offset = IK_geometric3(pickup_point_offset,angle)

            block_joint_angle_midpoint = IK_geometric3(midpoint,angle) # near pickup
            block_joint_angle_midpoint2 = IK_geometric3(midpoint2,angle) #near destination
            block_joint_angle_midpoint3 = IK_geometric3(midpoint3,anglei) #near intermediate
            #for second stack
            block_joint_angle_intermediate = IK_geometric3(intermediate_destination,anglei)
            block_joint_angle_intermediate_offset = IK_geometric3(intermediate_destination_offset,anglei)
            
            
            
            
            #offset from stack 5 onwards
            offset = np.array([-3,188,430])
            offset_ik = IK_geometric3(offset,angle)
            #offset for second stack pickup
            extra_stack = np.array([-80,250,5])
            extra_stack_offset = np.array([-80,250,300])
            extra_stack_offset_ik = IK_geometric3(extra_stack_offset,angle)           
           
            
            # for index in range(1,11):

            #     block_joint_angle_destination = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+index*35]),angled)
            #     block_joint_angle_destination_offset1 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*38+self.count_sky2*20]),angled)
            #     block_joint_angle_destination_offset2 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*42+self.count_sky2*60]),angled)

            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup)
            #     time.sleep(2)
            #     self.rxarm.set_closed()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset1)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination)
            #     time.sleep(2)
            #     self.rxarm.set_open()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.count_sky1+=1
            # self.set_next_state('idle')
            # self.count_sky1=1
            # self.count_sky2=1
            # for index in range(1,10):
            #     block_joint_angle_intermediate = IK_geometric3(np.array([intermediate_destination[0],intermediate_destination[1],intermediate_destination[2]+index*35]),anglei)
            #     block_joint_angle_intermediate_offset1 = IK_geometric3(np.array([intermediate_destination[0],intermediate_destination[1],intermediate_destination[2]+self.count_sky1*35+self.count_sky2*20]),anglei)
            #     block_joint_angle_intermediate_offset2 = IK_geometric3(np.array([intermediate_destination[0],intermediate_destination[1],intermediate_destination[2]+self.count_sky1*40+self.count_sky2*60]),anglei)
                
            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup)
            #     time.sleep(2)
            #     self.rxarm.set_closed()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint3)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_intermediate_offset1)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_intermediate)
            #     time.sleep(2)
            #     self.rxarm.set_open()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_intermediate_offset2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint3)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)

            # for index in range(1,5):

            #     block_joint_angle_destination = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+index*35]),angled)
            #     block_joint_angle_destination_offset1 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*35+self.count_sky2*20]),angled)
            #     block_joint_angle_destination_offset2 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*35+self.count_sky2*60]),angled)

            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup)
            #     time.sleep(2)
            #     self.rxarm.set_closed()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset1)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination)
            #     time.sleep(2)
            #     self.rxarm.set_open()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.count_sky1+=1

            # for index in range(5,11):
                        

            #     block_joint_angle_destination = IK_geometric3(np.array([[0],destination_point[1],destination_point[2]+index*35]),angled)
            #     block_joint_angle_destination_offset1 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*35+self.count_sky2*20]),angled)
            #     block_joint_angle_destination_offset2 = IK_geometric3(np.array([destination_point[0],destination_point[1],destination_point[2]+self.count_sky1*35+self.count_sky2*60]),angled)

            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup)
            #     time.sleep(2)
            #     self.rxarm.set_closed()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_pickup_offset)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.rxarm.set_positions(offset_ik) #new offset
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset1)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination)
            #     time.sleep(2)
            #     self.rxarm.set_open()
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_destination_offset2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint2)
            #     time.sleep(2)
            #     self.rxarm.set_positions(offset_ik) #new offset
            #     time.sleep(2)
            #     self.rxarm.set_positions(block_joint_angle_midpoint)
            #     time.sleep(2)
            #     self.count_sky1+=1
            self.count=1
            for index in range(1,5):
                block_joint_angle_destination = IK_geometric3(np.array([extra_stack[0],extra_stack[1],extra_stack[2]+index*35]),angled)
                block_joint_angle_destination_offset1 = IK_geometric3(np.array([extra_stack[0],extra_stack[1],extra_stack[2]+self.count_sky1*35+self.count_sky2*30]),angled)
                block_joint_angle_destination_offset2 = IK_geometric3(np.array([extra_stack[0],extra_stack[1],extra_stack[2]+self.count_sky1*35+self.count_sky2*60]),angled)
                
                self.rxarm.set_positions(block_joint_angle_pickup_offset)
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_pickup)
                time.sleep(2)
                self.rxarm.set_closed()
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_pickup_offset)
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_midpoint)
                time.sleep(2)
                self.rxarm.set_positions(extra_stack_offset_ik)
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_destination_offset1)
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_destination)
                time.sleep(2)
                self.rxarm.set_open()
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_destination_offset2)
                time.sleep(2)
                self.rxarm.set_positions(block_joint_angle_midpoint2)

                self.rxarm.set_positions(block_joint_angle_midpoint)
                time.sleep(2)


        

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
        
        joint_states = self.rxarm.joint_info.reshape(-1,5)
        with open('raw_joint_states2.csv', 'w', newline = '') as file:
            writer = csv.writer(file)
            for row in joint_states:
                writer.writerow(row)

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
        self.rxarm.test_sign = True
        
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
        
        joint_states = self.rxarm.joint_info.reshape(-1,5)
        with open('raw_teach_and_repeat.csv', 'w', newline = '') as file:
            writer = csv.writer(file)
            for row in joint_states:
                writer.writerow(row)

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