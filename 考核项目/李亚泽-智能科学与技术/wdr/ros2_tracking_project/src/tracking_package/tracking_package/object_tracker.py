import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, PointStamped
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
import cv2
import numpy as np
from .camera_calibration import CameraCalibration

class ObjectTracker(Node):
    def __init__(self):
        super().__init__('object_tracker')
        
        # 初始化参数
        self.declare_parameter('camera_info_path', 'config/camera_info.yaml')
        self.declare_parameter('target_color_low', [0, 100, 100])
        self.declare_parameter('target_color_high', [10, 255, 255])
        
        # 获取参数
        camera_info_path = self.get_parameter('camera_info_path').value
        self.target_color_low = np.array(self.get_parameter('target_color_low').value)
        self.target_color_high = np.array(self.get_parameter('target_color_high').value)
        
        # 初始化相机标定
        self.camera_calibration = CameraCalibration(camera_info_path)
        
        # 初始化CV桥接
        self.bridge = CvBridge()
        
        # 创建订阅者
        self.image_sub = self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            10
        )
        
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera_info',
            self.camera_info_callback,
            10
        )
        
        # 创建发布者
        self.processed_image_pub = self.create_publisher(Image, '/tracking/processed_image', 10)
        self.target_pose_pub = self.create_publisher(PoseStamped, '/tracking/target_pose', 10)
        self.target_point_pub = self.create_publisher(PointStamped, '/tracking/target_point', 10)
        self.marker_pub = self.create_publisher(Marker, '/tracking/target_marker', 10)
        
        # 跟踪状态
        self.tracking = False
        self.track_box = None
        self.tracker = None
        
        self.get_logger().info('Object tracker node initialized')
    
    def camera_info_callback(self, msg):
        # 如果通过参数提供了相机信息，可以忽略此回调
        pass
    
    def image_callback(self, msg):
        try:
            # 转换图像消息为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # 畸变校正
            undistorted_image = self.camera_calibration.undistort_image(cv_image)
            
            # 处理图像并检测目标
            processed_image, target_detected, bbox = self.process_image(undistorted_image)
            
            # 发布处理后的图像
            self.publish_processed_image(processed_image)
            
            if target_detected:
                # 计算并发布目标位置
                self.publish_target_position(bbox, msg.header)
                
        except Exception as e:
            self.get_logger().error(f'Error processing image: {str(e)}')
    
    def process_image(self, image):
        # 转换为HSV颜色空间
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 根据颜色阈值创建掩码
        mask = cv2.inRange(hsv, self.target_color_low, self.target_color_high)
        
        # 形态学操作去除噪声
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        
        # 查找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        target_detected = False
        bbox = None
        
        if contours:
            # 找到最大轮廓
            largest_contour = max(contours, key=cv2.contourArea)
            
            if cv2.contourArea(largest_contour) > 100:  # 最小面积阈值
                # 获取边界框
                x, y, w, h = cv2.boundingRect(largest_contour)
                bbox = (x, y, w, h)
                
                # 绘制边界框和中心点
                cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0), 2)
                center = (x + w // 2, y + h // 2)
                cv2.circle(image, center, 5, (0, 0, 255), -1)
                
                # 添加文本标签
                cv2.putText(image, "Target", (x, y - 10), 
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
                target_detected = True
        
        return image, target_detected, bbox
    
    def publish_processed_image(self, image):
        try:
            img_msg = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = "camera_frame"
            self.processed_image_pub.publish(img_msg)
        except Exception as e:
            self.get_logger().error(f'Error publishing processed image: {str(e)}')
    
    def publish_target_position(self, bbox, header):
        # 计算目标在图像中的中心位置
        x, y, w, h = bbox
        center_x = x + w / 2
        center_y = y + h / 2
        
        # 发布点消息
        point_msg = PointStamped()
        point_msg.header = header
        point_msg.point.x = center_x
        point_msg.point.y = center_y
        point_msg.point.z = 0.0
        self.target_point_pub.publish(point_msg)
        
        # 发布位姿消息（假设目标在固定距离，这里简化处理）
        pose_msg = PoseStamped()
        pose_msg.header = header
        pose_msg.header.frame_id = "camera_frame"
        
        # 简单的假设：图像中心对应世界坐标系原点
        # 实际应用中应该使用相机内参和深度信息进行坐标转换
        pose_msg.pose.position.x = (center_x - self.camera_calibration.camera_info.width / 2) / 100.0
        pose_msg.pose.position.y = (center_y - self.camera_calibration.camera_info.height / 2) / 100.0
        pose_msg.pose.position.z = 1.0  # 假设距离1米
        
        pose_msg.pose.orientation.w = 1.0  # 无旋转
        self.target_pose_pub.publish(pose_msg)
        
        # 发布可视化标记
        marker_msg = Marker()
        marker_msg.header = header
        marker_msg.header.frame_id = "camera_frame"
        marker_msg.ns = "target"
        marker_msg.id = 0
        marker_msg.type = Marker.SPHERE
        marker_msg.action = Marker.ADD
        marker_msg.pose = pose_msg.pose
        marker_msg.scale.x = 0.1
        marker_msg.scale.y = 0.1
        marker_msg.scale.z = 0.1
        marker_msg.color.r = 1.0
        marker_msg.color.g = 0.0
        marker_msg.color.b = 0.0
        marker_msg.color.a = 1.0
        marker_msg.lifetime.sec = 1
        self.marker_pub.publish(marker_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ObjectTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()