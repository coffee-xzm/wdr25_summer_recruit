//节点一，用于接收图片并去畸变

#include "rclcpp/rclcpp.hpp"
//话题所需消息类型：
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

#include "cv_bridge/cv_bridge.h"    //ros与cv类型互转
#include <opencv2/opencv.hpp>
//同步两个话题：
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>

#include <functional>
#include <rmw/qos_profiles.h>     //用于创建qos以匹配rosbag，使类型统一以成功接收话题

//合并同步消息;
using SyncMsg = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image,
    sensor_msgs::msg::CameraInfo>;


class ImgDealer :public rclcpp::Node{
private:
    cv::Mat dealed_img;
    message_filters::Subscriber<sensor_msgs::msg::Image> img_sub_;
    message_filters::Subscriber<sensor_msgs::msg::CameraInfo> info_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncMsg>> sync_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub;
    cv::Mat K=cv::Mat::eye(3, 3, CV_64F);
    cv::Mat D=cv::Mat::zeros(1,5,CV_64F);
    uint32_t img_w;
    uint32_t img_h;
    cv::Mat map1, map2;    // 预计算的重映射表
    bool if_first=true;

    //去畸变并发布
    void deal_img(const sensor_msgs::msg::Image::ConstSharedPtr &img,
         const sensor_msgs::msg::CameraInfo::ConstSharedPtr &info){
        //测试接受效果
        cv::Mat cv_img = cv_bridge::toCvShare(img,"bgr8")->image;
        
        // 预计算重映射表
        if(if_first){
            img_w=info->width;
            img_h=info->height;

            std::memcpy(K.data, info->k.data(), 9 * sizeof(double));
            std::memcpy(D.data, info->d.data(), 5 * sizeof(double));

            //计算映射表
            cv::Size img_size(info->width, info->height);
            cv::initUndistortRectifyMap(
                K, D, cv::Mat(),      // 无旋转
                K,                    // 保持内参不变
                img_size, CV_16SC2,   // 输出 map 类型
                map1, map2);

            
            if_first=false;
        }

        //去畸变以及其他处理：
        cv::remap(cv_img, dealed_img, map1, map2, cv::INTER_LINEAR);


        // std::cout<<K<<std::endl;
        // std::cout<<D<<std::endl;
        // std::cout<<std::endl;


        // cv::imshow("显示",dealed_img);
        // cv::waitKey(2);

        //发布者发布处理过的图片
        auto new_img = cv_bridge::CvImage(
            std_msgs::msg::Header(), "bgr8", dealed_img).toImageMsg();
        img_pub->publish(*new_img);
        

    }

public:
    ImgDealer(const std::string & name):Node(name){
        RCLCPP_INFO(this->get_logger(),"%s已启动",name.c_str());

        rmw_qos_profile_t qos = rmw_qos_profile_sensor_data;  //设置匹配的qos
        //订阅
        img_sub_.subscribe(this, "/image_raw",qos);
        info_sub_.subscribe(this, "/camera_info",qos);
        img_pub=this->create_publisher<sensor_msgs::msg::Image>("dealed_img",10);

        //同步器
        sync_ = std::make_shared<message_filters::Synchronizer<SyncMsg>>(
    SyncMsg(10), img_sub_, info_sub_);

        sync_->registerCallback(&ImgDealer::deal_img,this);

        // cv::namedWindow("显示", cv::WINDOW_NORMAL);
        // cv::resizeWindow("显示",640,480);

        // cv::Mat src = cv::imread("/home/hsx/Desktop/ros2_project/646470.png");
        // RCLCPP_INFO(this->get_logger(),
        //     "测试图: %dx%d  channels=%d",
        //     src.cols, src.rows, src.channels());
        
        // cv::imshow("显示",src);

        // cv::waitKey(10);
    }


};


int main(int argc,char** argv){
    rclcpp::init(argc,argv);

    auto node=std::make_shared<ImgDealer>("node1");

    rclcpp::spin(node);

    rclcpp::shutdown();
    
    
    return 0;
}