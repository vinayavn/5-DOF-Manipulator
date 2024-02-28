#!/usr/bin/env python3

"""!
Class to represent the camera.
"""
 
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, MultiThreadedExecutor

import cv2
import time
import numpy as np
from PyQt5.QtGui import QImage
from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
from apriltag_msgs.msg import *
from cv_bridge import CvBridge, CvBridgeError


class Camera():
    """!
    @brief      This class describes a camera.
    """

    def __init__(self):
        """!
        @brief      Construcfalsets a new instance.
        """
        self.VideoFrame = np.zeros((720,1280, 3)).astype(np.uint8)
        self.GridFrame = np.zeros((720,1280, 3)).astype(np.uint8)
        self.TagImageFrame = np.zeros((720,1280, 3)).astype(np.uint8)
        self.DepthFrameRaw = np.zeros((720,1280)).astype(np.uint16)
        """ Extra arrays for colormaping the depth image"""
        self.DepthFrameHSV = np.zeros((720,1280, 3)).astype(np.uint8)
        self.DepthFrameRGB = np.zeros((720,1280, 3)).astype(np.uint8)


        # mouse clicks & calibration variables
        self.cameraCalibrated = False
        # self.intrinsic_matrix = np.eye(3)
        self.intrinsic_matrix = np.array([[908.387912, 0, 658.42046],
                                          [0, 905.6369, 366.998088],
                                          [0, 0 ,1]])
        self.extrinsic_matrix = np.eye(4)
        self.inv_intrinsic = np.linalg.inv(self.intrinsic_matrix)
        self.inv_extrinsic=np.eye(4)    
        self.disCoeffs = np.array([0.16670209169387817, -0.5199400186538696,
                               -0.0008468938758596778, 0.00131043151486665, 0.4870024621486664])
        self.homography_matrix=np.array([])
        self.last_click = np.array([0, 0])
        self.new_click = False
        self.rgb_click_points = np.zeros((5, 2), int)
        self.depth_click_points = np.zeros((5, 2), int)
        self.grid_x_points = np.arange(-450, 500, 50)
        self.grid_y_points = np.arange(-175, 525, 50)
        self.grid_points = np.array(np.meshgrid(self.grid_x_points, self.grid_y_points))
        self.tag_detections = np.array([])
        #known locs of tags for calibration
        self.tag_locations=np.array([[-250, -25], [250, -25], [250, 275], [-250,275],[12.5,337.5]])
        #stores plane eq for smoothing out z offset
        self.planar_coefs=np.array([])
        """ block info """
        self.block_contours = np.array([])
        self.block_detections = np.array([],dtype=object)
        self.colors= list((
            {'id': 'red', 'color': (0, 170, 100),'order':0},
            {'id': 'red2', 'color': (175, 170, 100),'order':0},
            {'id': 'orange', 'color': (10, 180, 170),'order':1},
            {'id': 'yellow', 'color': (24, 184, 173),'order':2},
            {'id': 'green', 'color': (74, 135, 105),'order':3},
            {'id': 'blue', 'color': (104, 200, 107),'order':4},
            {'id': 'violet', 'color': (113, 120, 95),'order':5})
        )#some of these need to be tuned just a little bit still, 
         #and our current color labeling only uses H
        self.s_low=38
        self.v_low=32
        self.s_high=255
        self.v_high=255

        self.h_low= [0,50,95,170]
        self.h_high=[35,90,150,180]
        
        #image saving
        self.save_img_flag=False

    def processVideoFrame(self):
        """!
        @brief      Process a video frame
        """
        #move camera perspective to line up with platform
        #virtual_rgb,virtual_depth=self.virtualCamera()     
        #align apriltags with center of gui screen for rgb and depth
        rgb_img=self.VideoFrame.copy()
        depth_img=self.DepthFrameRaw.copy()
        
        projected_img = cv2.warpPerspective(rgb_img,self.homography_matrix,
                        (rgb_img.shape[1],rgb_img.shape[0]))
        projected_depth=cv2.warpPerspective(depth_img,self.homography_matrix,
                        (depth_img.shape[1],depth_img.shape[0]))
        #run block detection 
        projected_img= self.blockDetector(frame=projected_img)
        
        self.VideoFrame = projected_img
        self.DepthFrameRaw = projected_depth
        
        if self.save_img_flag:
            print(self.block_detections)
            rgbfolder=r'../media/rgb_im.png'
            depthfolder=r'../media/depth_im.png'
            projected_img=cv2.cvtColor(projected_img, cv2.COLOR_BGR2RGB)
            cv2.imwrite(rgbfolder,projected_img)
            cv2.imwrite(depthfolder,projected_depth)
        

    def ColorizeDepthFrame(self):
        """!
        @brief Converts frame to colormaped formats in HSV and RGB
        """
        self.DepthFrameHSV[..., 0] = self.DepthFrameRaw >> 1
        self.DepthFrameHSV[..., 1] = 0xFF
        self.DepthFrameHSV[..., 2] = 0x9F
        self.DepthFrameRGB = cv2.cvtColor(self.DepthFrameHSV,
                                          cv2.COLOR_HSV2RGB)

    def loadVideoFrame(self):
        """!
        @brief      Loads a video frame.
        """
        self.VideoFrame = cv2.cvtColor(
            cv2.imread("data/rgb_image.png", cv2.IMREAD_UNCHANGED),
            cv2.COLOR_BGR2RGB)

    def loadDepthFrame(self):
        """!
        @brief      Loads a depth frame.
        """
        self.DepthFrameRaw = cv2.imread("data/raw_depth.png",
                                        0).astype(np.uint16)

    def convertQtVideoFrame(self):
        """!
        @brief      Converts frame to format suitable for Qt

        @return     QImage
        """

        try:
            frame = cv2.resize(self.VideoFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0],
                         QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtGridFrame(self):
        """!
        @brief      Converts frame to format suitable for Qt

        @return     QImage
        """

        try:
            frame = cv2.resize(self.GridFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0],
                         QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtDepthFrame(self):
        """!
       @brief      Converts colormaped depth frame to format suitable for Qt

       @return     QImage
       """
        try:
            img = QImage(self.DepthFrameRGB, self.DepthFrameRGB.shape[1],
                         self.DepthFrameRGB.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtTagImageFrame(self):
        """!
        @brief      Converts tag image frame to format suitable for Qt

        @return     QImage
        """

        try:
            frame = cv2.resize(self.TagImageFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0],
                         QImage.Format_RGB888)
            return img
        except:
            return None

    def getAffineTransform(self, coord1, coord2):
        """!
        @brief      Find the affine matrix transform between 2 sets of corresponding coordinates.

        @param      coord1  Points in coordinate frame 1
        @param      coord2  Points in coordinate frame 2

        @return     Affine transform between coordinates.
        """
        pts1 = coord1[0:3].astype(np.float32)
        pts2 = coord2[0:3].astype(np.float32)
        print(cv2.getAffineTransform(pts1, pts2))
        return cv2.getAffineTransform(pts1, pts2)

    def loadCameraCalibration(self, file):
        """!
        @brief      Load camera intrinsic matrix from file.

                    TODO: use this to load in any calibration files you need to

        @param      file  The file
        """
        pass

    def blockDetector(self, frame):
        """!
        @brief      Detect blocks from rgb

                    TODO: Implement your block detector here. You will need to locate blocks in 3D space and put their XYZ
                    locations in self.block_detections
        """ 
        
        block_det=np.array([])
        font=cv2.FONT_HERSHEY_SIMPLEX
        # self.block_detections=np.empty((0,4))     
        
        #cnt_img,depth_data=self.virtualCamera()
        #hsv_img=cv2.cvtColor(cnt_img, cv2.COLOR_BGR2HSV)
        
        
        #depth_data=cv2.warpPerspective(depth_data,self.homography_matrix,
         #                   (depth_data.shape[1],depth_data.shape[0])) 
        hsv_img=cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)
        cnt_img=frame.copy()    
        

        #masking out robot arm base, this needs some tuning
        mask = np.zeros_like(hsv_img[:,:,0], dtype=np.uint8)
        cv2.rectangle(mask, (140,35),(1140,685), 255, cv2.FILLED)
        cv2.rectangle(mask, (565,360),(715,685), 0, cv2.FILLED)

        #this is a binary image that is the result of (mask && inside our depth range)
        thresh=np.zeros_like(hsv_img[:,:,0], dtype=np.uint8)

        for i in range(len(self.h_low)):
            curr_color=cv2.inRange(hsv_img,(self.h_low[i],self.s_low,self.v_low),(self.h_high[i],self.s_high,self.v_high))
            thresh=cv2.bitwise_or(curr_color,thresh)
        
            
        thresh=cv2.bitwise_and(thresh,mask)
        
        #cv2.imshow('pre-filters',thresh)
        
        kernel=np.ones((5,5),np.uint8)
        thresh=cv2.erode(thresh, kernel, iterations=2)  
        thresh=cv2.dilate(thresh,kernel,iterations=2)
        
        #cv2.imshow('between',thresh)
        
        thresh=cv2.blur(thresh, (10,10))
        _,thresh=cv2.threshold(thresh, 175,255,cv2.THRESH_BINARY)
        
        #function call for finding color label values
        #self.characterize_color(hsv_img,thresh)
        
        #cv2.imshow('thresh',thresh)   
        
        #this is the contours which are colored white in thresh
        block_contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        #draws raw contours, useful for debugging
        #cv2.drawContours(cnt_img, block_contours, -1, (0,255,255), thickness=1)
        
        
        #for each block in the frame, we want some information
        for contour in block_contours:
            #location and orientation
            rectangle=cv2.minAreaRect(contour)
            width, height = rectangle[1]
            
            area = width * height
            theta = int(rectangle[2])
           
            #color label
            color,order= self.retrieve_area_color(hsv_img, contour, self.colors)
           
            #finding center of contour
            M = cv2.moments(contour)
            if(M['m00']!=0):
                cx = int(M['m10']/M['m00'])
                cy = int(M['m01']/M['m00'])
            else:
                cx = int(M['m10']/.0001)
                cy = int(M['m01']/.0001)

            #sampling depth to detect stacks
            off=[-5,0,5]
            deps=[]
            for i in range(3):
                for j in range(3):
                    deps.append(self.DepthFrameRaw[cy+off[i]][cx+off[j]])
            depth=min(deps)
            deps=np.reshape(deps, (3,3))
            
            #transforming pixel to world
            #excluding long objects that are below stack height
            world=self.transform_pixel_2_world(np.array([cx,cy,depth]))
            if (width/height>1.6 or height/width > 1.6) and world[2]<35:
                continue
            #excluding all objects short enough
            if world[2]<=19:
                continue
            world=(int(world[0]),int(world[1]),int(world[2]))

            #saving all useful info about detected blocks    
            block_det=np.append(block_det,[world, theta, area, color,order])
            
            #labelling blocks in image frame
            cv2.drawContours(cnt_img,[np.int0(cv2.boxPoints(cv2.minAreaRect(contour)))], 0, (255,0,0),1)
            cv2.putText(cnt_img, color, (cx-30, cy-40), font, 0.5, (0,255,255), thickness=2)
            cv2.putText(cnt_img, str(int(theta)), (cx, cy), font, 0.5, (255,255,255), thickness=2)
            location=f"({world[0]}, {world[1]}, {world[2]})"
            #cv2.putText(cnt_img,location,(cx+10,cy+30),font,0.5,(0,255,0),thickness=2)
            area=int(area)
            #cv2.putText(cnt_img, str(area),(cx+10,cy+60),font,0.5,(0,255,150),thickness=2)
            
            
            
        
        #reshaping to have each row be a block
        block_det=np.reshape(block_det,(int(block_det.size/5), 5))
        #saving
        self.block_detections=block_det
        # print(self.extrinsic_matrix)
        # print("\n")
        # print(self.block_detections)
        # print("\n")
        return cnt_img
        
        
        
    def characterize_color(self,hsv_img, mask):
        mean_s_v=cv2.mean(hsv_img, mask=mask)[1:]
        rows,cols=np.where(mask==255)
        pixels=list(zip(rows,cols))
        pixel_colors=[hsv_img[row,col][0] for row,col in pixels]
        H_mean=self.circular_mean(pixel_colors*2,degrees=True)
        H_mean=np.rad2deg(H_mean)
        H_mean=H_mean if H_mean<=360 else H_mean-360
        
        #print(f"H: {H_mean}, S: {mean_s_v[0]}, V: {mean_s_v[1]}")
        

    
        
    def circular_mean(self, angles, degrees=False):
        """
        @brief    helper func for retrieve_area_color that finds circular mean of all values in "angles",
                  assumed to be a list of Hue values
        """
        if degrees:
            angles=np.deg2rad(angles)
        sinsum=np.sum(np.sin(angles))
        cossum=np.sum(np.cos(angles))
        return np.arctan2(sinsum,cossum)    
    
    
        
    def retrieve_area_color(self, data, contour, labels):
        """
        @brief expects an HSV image, "data", a contour detailing where the blocks are, 
                and a list of appropriate labels
        """
        #masking out anything that isn't the current contour
        mask = np.zeros(data.shape[:2], dtype="uint8")
        cv2.drawContours(mask, [contour], -1, 255, -1)

        #here, we use the circular mean function to get the average hue value for the block
        #this helps prevent red=0 and red=180 wraparound from being a problem
        rows,cols=np.where(mask==255)
        pixels=list(zip(rows,cols))
        pixel_colors=[data[row,col][0] for row,col in pixels]
        H_mean=self.circular_mean(pixel_colors*2,degrees=True)
        H_mean=np.rad2deg(H_mean)
        H_mean=H_mean if H_mean<=360 else H_mean-360
        #H_mean/=2
        
        #finding the color label with a hue value closest to the current block
        min_dist = (np.inf,None)
        order=0
        for label in labels:
            d = label["color"][0] - H_mean
            if abs(d) < abs(min_dist[0]):
                min_dist = (d, label["id"])
                order=label['order']
        if min_dist[1]=="red2":
            min_dist=(0,"red")
        return min_dist[1],order
        
        
        
        
    def detectBlocksInDepthImage(self):
        """!
        @brief      Detect blocks from depth

                    TODO: Implement a blob detector to find blocks in the depth image
        """
        pass

    def projectGridInRGBImage(self):
        """!
        @brief      projects

                    TODO: Use the intrinsic and extrinsic matricies to project the gridpoints 
                    on the board into pixel coordinates. copy self.VideoFrame to self.GridFrame and
                    and draw on self.GridFrame the grid intersection points from self.grid_points
                    (hint: use the cv2.circle function to draw circles on the image)
        """
        grid_image=self.VideoFrame.copy()
        # # transforming from world frame to pixel frame
        # # as far as we can tell, (pixel coord) = homography^-1*K*(1/z)*H*(world coord)
        
        if self.cameraCalibrated == True:
            # reshaping self.grid_points to be more usable
            x,y= self.grid_points[0,:,:], self.grid_points[1,:,:]
            world=np.array([x.flatten(),y.flatten()]).T
            world=np.column_stack((world,np.zeros(world.shape[0]),np.ones(world.shape[0])))
              
            # transformation from world coordinates to warped camera view pixel coordinates
            #first we multiply by extrinsic matrix to get from world frame to camera frame
            warp=np.matmul(self.extrinsic_matrix, world.T)   
            
            #multiplying by intrinsic matrix to get from camera to image frame
            warp=np.matmul(self.intrinsic_matrix,warp[:3])
            
            #then multiply by homography matrix to get from image frame to warped frame displayed in gui
            warp=np.matmul(self.homography_matrix,warp)
            
            #divide by third row fully get to correct pixel values for grid points
            x_coords=np.divide(warp[0],warp[2])
            y_coords=np.divide(warp[1],warp[2])
            warp=np.row_stack((x_coords,y_coords,np.ones((1,x_coords.size))))
            
            # drawing the dots at vertices, in a lovely shade of magenta
            PURPLE=(255,0,255)
            for i in range(warp.shape[1]):
                center=(int(warp[0][i]),int(warp[1][i]))
                cv2.circle(grid_image,center, 3, PURPLE, -1)
            self.GridFrame=grid_image
        else:
            self.GrideFrame=grid_image
            
    
    def transform_pixel_2_world(self, coord):
        """
        @brief      This is a function to transform a single (x,y,depth) point from pixel frame (post-homography)
                    to world frame

        """
        pixel_coordinate=[[coord[0]],[coord[1]],[1]]
        #pixel frame -> camera frame
        if(self.cameraCalibrated==True):
            pixel_coordinate=np.matmul(np.linalg.inv(self.homography_matrix),pixel_coordinate)
            pixel_coordinate/=pixel_coordinate[2]
        camera_coordinate = coord[2] * np.matmul(self.inv_intrinsic, pixel_coordinate)
        
        # camera frame -> world frame      
        camera_coordinate =  np.append(camera_coordinate, [[1]], axis=0) 
        world_coordinate = np.matmul(self.inv_extrinsic, camera_coordinate) 
        
        # using plane solved during calibration to solve z offset
        if(self.cameraCalibrated==True): 
            A,B,C=self.planar_coefs
            offset_z=(A*world_coordinate[0]+B*world_coordinate[1]+C)
            world_coordinate[2,0]-=offset_z
        return (world_coordinate[0,0],world_coordinate[1,0],world_coordinate[2,0])
    
    def virtualCamera(self):
        
        K = self.intrinsic_matrix
        T_i = self.extrinsic_matrix
        T_f = np.array([[1,0,0,0],
                    [0,-1,0,175],
                    [0,0,-1,1000],
                    [0,0,0,1]])
        scale_factor=1.2
        rgb_img = self.VideoFrame.copy()
        h, w = rgb_img.shape[:2]
        
        # Calculate the relative transformation matrix between the initial and final camera poses
        T_relative = np.dot(T_f, np.linalg.inv(T_i))
        
        # Compute the new projection matrix for the RGB image
        P_new = np.dot(K, T_relative[:3, :3])
        P_inv = np.linalg.inv(P_new)
        
        # Compute the homography for RGB image
        H_rgb = np.dot(P_new, np.linalg.inv(K))
        
        # Create a larger canvas for RGB
        enlarged_h_rgb, enlarged_w_rgb = int(h * scale_factor), int(w * scale_factor)
        
        # Warp the RGB image using the computed homography onto the larger canvas
        warped_rgb = cv2.warpPerspective(rgb_img, H_rgb, (enlarged_w_rgb, enlarged_h_rgb))
        
        # For the depth values, we first transform them to 3D points, apply the T_relative transformation, and then project them back to depth values
        # Back-project to 3D camera coordinates
        u = np.repeat(np.arange(w)[None, :], h, axis=0)
        v = np.repeat(np.arange(h)[:, None], w, axis=1)
        
        Z = self.DepthFrameRaw.copy()
        X = (u - K[0,2]) * Z / K[0,0]
        Y = (v - K[1,2]) * Z / K[1,1]
        
        # Homogeneous coordinates in the camera frame
        points_camera_frame = np.stack((X, Y, Z, np.ones_like(Z)), axis=-1)
        
        # Apply the relative transformation to the depth points
        points_transformed = np.dot(points_camera_frame, T_relative.T)
        
        # Project back to depth values
        depth_transformed = points_transformed[..., 2]
        
        # Create a larger canvas for depth
        enlarged_h_depth, enlarged_w_depth = int(h * scale_factor), int(w * scale_factor)
        
        # Use the same homography as RGB for depth
        warped_depth = cv2.warpPerspective(depth_transformed, H_rgb, (enlarged_w_depth, enlarged_h_depth))
        
        return warped_rgb, warped_depth 
           
    

     
    def drawTagsInRGBImage(self, msg):
        """
        @brief      Draw tags from the tag detection

                    TODO: Use the tag detections output, to draw the corners/center/tagID of
                    the apriltags on the copy of the RGB image. And output the video to self.TagImageFrame.
                    Message type can be found here: /opt/ros/humble/share/apriltag_msgs/msg

                    center of the tag: (detection.centre.x, detection.centre.y) they are floats
                    id of the tag: detection.id
        """
        modified_image = self.VideoFrame.copy()
        
        # add storing tags for other usage
        self.tag_detections = msg.detections
        
        RED = (255, 0, 0)
        GREEN = (0, 255, 0)
        BLUE = (0, 0, 255)
        
        for detect in msg.detections:
            if self.cameraCalibrated == False:
                # locate center of apriltage
                center = (int(detect.centre.x), int(detect.centre.y))
                cv2.circle(modified_image, center, 3, RED, -1)
            
                # put the ids of the tag on the top right corner of the boxes
                id_location = (int(detect.centre.x) + 20, int(detect.centre.y) - 20)
                cv2.putText(modified_image, f'ID:{str(detect.id)}', id_location, cv2.FONT_HERSHEY_SIMPLEX, 1, GREEN, 2)
                
                # draw the block on the apriltag
                cv2.line(modified_image, (int(detect.corners[0].x), int(detect.corners[0].y)), 
                            (int(detect.corners[1].x), int(detect.corners[1].y)), BLUE, 2)
                
                cv2.line(modified_image, (int(detect.corners[1].x), int(detect.corners[1].y)), 
                            (int(detect.corners[2].x), int(detect.corners[2].y)), BLUE, 2)
                
                cv2.line(modified_image, (int(detect.corners[2].x), int(detect.corners[2].y)), 
                            (int(detect.corners[3].x), int(detect.corners[3].y)), BLUE, 2)
                
                cv2.line(modified_image, (int(detect.corners[3].x), int(detect.corners[3].y)),
                            (int(detect.corners[0].x), int(detect.corners[0].y)), BLUE, 2)
            else:
                # projected centre
                center = np.array([[detect.centre.x, detect.centre.y]], dtype='float32')
                center = np.array([center])
                transformed_center = cv2.perspectiveTransform(center, self.homography_matrix)[0][0]
                cv2.circle(modified_image, (int(transformed_center[0]), int(transformed_center[1])), 3, RED, -1)

                # projected ID
                id_location = np.array([[detect.centre.x + 20, detect.centre.y - 20]], dtype='float32')
                id_location = np.array([id_location])
                transformed_id_location = cv2.perspectiveTransform(id_location, self.homography_matrix)[0][0]
                cv2.putText(modified_image, f'ID:{str(detect.id)}', (int(transformed_id_location[0]), int(transformed_id_location[1])), cv2.FONT_HERSHEY_SIMPLEX, 1, GREEN, 2)
            
                # projected lines
                for i in range(4):
                    start_point = np.array([[detect.corners[i].x, detect.corners[i].y]], dtype='float32') 
                    start_point = np.array([start_point])
                    transformed_start_point = cv2.perspectiveTransform(start_point, self.homography_matrix)[0][0]
                    
                    end_point = np.array([[detect.corners[(i+1)%4].x, detect.corners[(i+1)%4].y]], dtype='float32')
                    end_point = np.array([end_point])
                    transformed_end_point = cv2.perspectiveTransform(end_point, self.homography_matrix)[0][0]
                    cv2.line(modified_image, (int(transformed_start_point[0]), int(transformed_start_point[1])),
                            (int(transformed_end_point[0]), int(transformed_end_point[1])), BLUE, 2)  
        
        self.TagImageFrame = modified_image
        
        
class ImageListener(Node):
    def __init__(self, topic, camera):
        super().__init__('image_listener')
        self.topic = topic
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, data.encoding)
        except CvBridgeError as e:
            print(e)
                    
        self.camera.VideoFrame = cv_image
        #do transformations on video frame just before its sent to the gui
        if self.camera.cameraCalibrated == True:
            self.camera.processVideoFrame()
            


class TagDetectionListener(Node):
    def __init__(self, topic, camera):
        super().__init__('tag_detection_listener')
        self.topic = topic
        self.tag_sub = self.create_subscription(
            AprilTagDetectionArray,
            topic,
            self.callback,
            10
        )
        self.camera = camera

    def callback(self, msg):
        self.camera.tag_detections = msg
        if np.any(self.camera.VideoFrame != 0):
            self.camera.drawTagsInRGBImage(msg)


class CameraInfoListener(Node):
    def __init__(self, topic, camera):
        super().__init__('camera_info_listener')  
        self.topic = topic
        self.tag_sub = self.create_subscription(CameraInfo, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        self.camera.intrinsic_matrix = np.reshape(data.k, (3, 3))
        # print(self.camera.intrinsic_matrix)


class DepthListener(Node):
    def __init__(self, topic, camera):
        super().__init__('depth_listener')
        self.topic = topic
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        try:
            cv_depth = self.bridge.imgmsg_to_cv2(data, data.encoding)
            # cv_depth = cv2.rotate(cv_depth, cv2.ROTATE_180)
        except CvBridgeError as e:
            print(e)
        
        # self.camera.DepthFrameRaw = self.camera.DepthFrameRaw / 2
        if self.camera.cameraCalibrated==True:
            DepthFrameWarped = cv2.warpPerspective(cv_depth,self.camera.homography_matrix, 
                                                    (cv_depth.shape[1],cv_depth.shape[0]))
            self.camera.DepthFrameRaw=DepthFrameWarped
        else:
            self.camera.DepthFrameRaw = cv_depth
        self.camera.ColorizeDepthFrame()


class VideoThread(QThread):
    updateFrame = pyqtSignal(QImage, QImage, QImage, QImage)

    def __init__(self, camera, parent=None):
        QThread.__init__(self, parent=parent)
        self.camera = camera
        image_topic = "/camera/color/image_raw"
        depth_topic = "/camera/aligned_depth_to_color/image_raw"
        camera_info_topic = "/camera/color/camera_info"
        tag_detection_topic = "/detections"
        image_listener = ImageListener(image_topic, self.camera)
        depth_listener = DepthListener(depth_topic, self.camera)
        camera_info_listener = CameraInfoListener(camera_info_topic,
                                                  self.camera)
        tag_detection_listener = TagDetectionListener(tag_detection_topic,
                                                      self.camera)
        
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(image_listener)
        self.executor.add_node(depth_listener)
        self.executor.add_node(camera_info_listener)
        self.executor.add_node(tag_detection_listener)

    def run(self):
        if __name__ == '__main__':
            cv2.namedWindow("Image window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Depth window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Tag window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Grid window", cv2.WINDOW_NORMAL)
            time.sleep(0.5)
        try:
            while rclpy.ok():
                start_time = time.time()

                

                rgb_frame = self.camera.convertQtVideoFrame()
                depth_frame = self.camera.convertQtDepthFrame()
                tag_frame = self.camera.convertQtTagImageFrame()
                self.camera.projectGridInRGBImage()
                grid_frame = self.camera.convertQtGridFrame()
                if ((rgb_frame != None) & (depth_frame != None)):
                    self.updateFrame.emit(
                        rgb_frame, depth_frame, tag_frame, grid_frame)
                self.executor.spin_once() # comment this out when run this file alone.
                elapsed_time = time.time() - start_time
                sleep_time = max(0.03 - elapsed_time, 0)
                time.sleep(sleep_time)

                if __name__ == '__main__':
                    cv2.imshow(
                        "Image window",
                        cv2.cvtColor(self.camera.VideoFrame, cv2.COLOR_RGB2BGR))
                    cv2.imshow("Depth window", self.camera.DepthFrameRGB)
                    cv2.imshow(
                        "Tag window",
                        cv2.cvtColor(self.camera.TagImageFrame, cv2.COLOR_RGB2BGR))
                    cv2.imshow("Grid window",
                        cv2.cvtColor(self.camera.GridFrame, cv2.COLOR_RGB2BGR))
                    cv2.waitKey(3)
                    time.sleep(0.03)
        except KeyboardInterrupt:
            pass
        
        self.executor.shutdown()
        

def main(args=None):
    rclpy.init(args=args)
    try:
        camera = Camera()
        videoThread = VideoThread(camera)
        videoThread.start()
        try:
            videoThread.executor.spin()
        finally:
            videoThread.executor.shutdown()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()