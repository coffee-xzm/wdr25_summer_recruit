import yaml
import numpy as np
import cv2
from sensor_msgs.msg import CameraInfo

class CameraCalibration:
    def __init__(self, camera_info_path=None):
        if camera_info_path:
            self.load_camera_info(camera_info_path)
    
    def load_camera_info(self, file_path):
        with open(file_path, 'r') as file:
            data = yaml.safe_load(file)
        
        self.camera_info = CameraInfo()
        self.camera_info.height = data['image_height']
        self.camera_info.width = data['image_width']
        self.camera_info.distortion_model = data['distortion_model']
        self.camera_info.d = data['distortion_coefficients']['data']
        self.camera_info.k = data['camera_matrix']['data']
        self.camera_info.r = data['rectification_matrix']['data']
        self.camera_info.p = data['projection_matrix']['data']
        
        # Create undistortion maps
        self.map1, self.map2 = cv2.initUndistortRectifyMap(
            np.array(self.camera_info.k).reshape(3, 3),
            np.array(self.camera_info.d),
            np.array(self.camera_info.r).reshape(3, 3),
            np.array(self.camera_info.p).reshape(3, 4),
            (self.camera_info.width, self.camera_info.height),
            cv2.CV_32FC1
        )
    
    def undistort_image(self, image):
        return cv2.remap(image, self.map1, self.map2, cv2.INTER_LINEAR)