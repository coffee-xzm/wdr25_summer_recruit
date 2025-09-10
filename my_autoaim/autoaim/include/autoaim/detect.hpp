#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>

#include <vector>

class detector : public rclcpp::Node
{
public:
  detector();
  void image_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg);
  std::vector<Armor> find_armor(cv::Mat &image);
  void armor_visualization(cv::Mat &image, std::vector<Armor> &armors);
private:
  image_transport::Publisher processed_image_pub_;
  std::vector<Armor> armors;
};