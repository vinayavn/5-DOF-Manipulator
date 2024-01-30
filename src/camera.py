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
        self.tag_locations=np.array([[-250, -25], [250, -25], [250, 275], [-250,275]])
        """ block info """
        self.block_contours = np.array([])
        self.block_detections = np.array([])
        self.modified_points = np.array([])

    def processVideoFrame(self):
        """!
        @brief      Process a video frame
        """
        cv2.drawContours(self.VideoFrame, self.block_contours, -1,
                         (255, 0, 255), 3)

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

    def blockDetector(self):
        """!
        @brief      Detect blocks from rgb

                    TODO: Implement your block detector here. You will need to locate blocks in 3D space and put their XYZ
                    locations in self.block_detections
        """
        pass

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
        pass
     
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
        
        # Write your code here
        
        # add storing tags for other usage
        self.tag_detections = msg.detections
        
        # RED = (255, 0, 0)
        # GREEN = (0, 255, 0)
        # BLUE = (0, 0, 255)
        
        # for detect in msg.detections:
        #     # locate center of apriltage
        #     center = (int(detect.centre.x), int(detect.centre.y))
        #     cv2.circle(modified_image, center, 3, RED, -1)
        
        #     # put the ids of the tag on the top right corner of the boxes
        #     id_location = (int(detect.centre.x) + 30, int(detect.centre.y) - 30)
        #     cv2.putText(modified_image, f"ID:{str(detect.id)}", id_location, cv2.FONT_HERSHEY_SIMPLEX, 1, GREEN, 2)
            
        #     # draw the block on the apriltag
        #     cv2.line(modified_image, (int(detect.corners[0].x), int(detect.corners[0].y)), 
        #              (int(detect.corners[1].x), int(detect.corners[1].y)), BLUE, 2)
            
        #     cv2.line(modified_image, (int(detect.corners[1].x), int(detect.corners[1].y)), 
        #              (int(detect.corners[2].x), int(detect.corners[2].y)), BLUE, 2)
            
        #     cv2.line(modified_image, (int(detect.corners[2].x), int(detect.corners[2].y)), 
        #              (int(detect.corners[3].x), int(detect.corners[3].y)), BLUE, 2)
            
        #     cv2.line(modified_image, (int(detect.corners[3].x), int(detect.corners[3].y)),
        #              (int(detect.corners[0].x), int(detect.corners[0].y)), BLUE, 2)
            
        # # TODO: use cv2.warpPerspective with the homography matrix to adjust the positions of the drawings 
        # if self.cameraCalibrated == True:
        #     modified_image = cv2.warpPerspective(modified_image, self.homography_matrix,
        #                                         (modified_image.shape[1], modified_image.shape[0]))\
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
            
        # homography part, added the if and else statement here          
        if self.camera.cameraCalibrated == False:
            self.camera.VideoFrame = cv_image
        else:     
            projected_img = cv2.warpPerspective(cv_image,self.camera.homography_matrix,
                                          (cv_image.shape[1],cv_image.shape[0]))
            self.camera.VideoFrame = projected_img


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
        self.camera.DepthFrameRaw = cv_depth
        # self.camera.DepthFrameRaw = self.camera.DepthFrameRaw / 2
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