#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.h"
#include "armor_detector.hpp"
#include <opencv2/opencv.hpp>

class DetectorNode : public rclcpp::Node {
public:
    DetectorNode() : Node("detector_node") {
        // 订阅图像话题
        //设置调整qos和bag一样
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/image_raw",
            qos,
            std::bind(&DetectorNode::imageCallback, this, std::placeholders::_1)
        );

        // 发布可视化图像
        image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/debug_image", 10);

        // 初始化去畸变参数
        camera_matrix_ = (cv::Mat_<double>(3,3) << 
            2339.54507, 0, 732.44499,
            0, 2336.57684, 517.81995,
            0, 0, 1
        );
        dist_coeffs_ = (cv::Mat_<double>(1,5) << -0.058438, -0.341501, -0.000773, 0.000679, 0.0);

        // 初始化装甲板检测器
        armor_detector_ = std::make_shared<ArmorDetector>();
    }
 
private:
    void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr &msg) {
        // 转为OpenCV图像
        cv::Mat frame = cv_bridge::toCvCopy(msg, "bgr8")->image;

        // 去畸变
        cv::Mat frame_undistorted;
        cv::undistort(frame, frame_undistorted, camera_matrix_, dist_coeffs_);

        // 检测装甲板
        std::vector<Armor> armors = armor_detector_->detect(frame_undistorted);

        
        // 绘制装甲板（绿色）
        for(const auto&roirect:armors){

           /*std::vector<cv::Point2f> pts_original;
            std::vector<cv::Point2f> pts_undist{roirect.rect.tl(), roirect.rect.br()};
            cv::undistortPoints(pts_undist, pts_original, camera_matrix_, dist_coeffs_, cv::noArray(), camera_matrix_);*/

            //cv::rectangle(frame, pts_original[0], pts_original[1], cv::Scalar(0, 255, 0), 3);
            cv::rectangle(frame_undistorted, roirect.rect.tl(), roirect.rect.br(), cv::Scalar(0, 255, 0), 3);
            cv::circle(frame_undistorted, roirect.center, 3, cv::Scalar(0, 0, 255), -1);
        }

        // 绘制灯条（红色）
    for (const auto &lb : armor_detector_->last_lightbars_) {
        cv::Point2f pts[4];
        lb.points(pts);
        for (int i = 0; i < 4; i++) {
        cv::line(frame_undistorted, pts[i], pts[(i+1)%4], cv::Scalar(0,0,255), 2); 
        }
    }

        // 发布可视化图像
        auto out_msg = cv_bridge::CvImage(msg->header, "bgr8", frame_undistorted).toImageMsg();
        image_pub_->publish(*out_msg);
    }

    // 成员变量
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
    cv::Mat camera_matrix_, dist_coeffs_;
    std::shared_ptr<ArmorDetector> armor_detector_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectorNode>());
    rclcpp::shutdown();
    return 0;
}
