#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <image_transport/image_transport.hpp>

#include <vector>

namespace autoaim
{
    class Tracker
    {
    public:
        Tracker();

        // 初始化或重置追踪器
        void init(const Armor& armor);

        // 预测目标状态
        cv::Point3f predict();

        // 使用新的装甲板信息更新追踪器
        void update(const Armor& armor);

        // 获取当前追踪状态
        SystemState get_state() const { return state; }

    private:
        cv::KalmanFilter kf;
        state state;
        
        // 状态量: [x, y, z, r,vx, vy, vz] 
        // 测量量: [x, y, z, r]
        static const int state_dim = 7;
        static const int measure_dim = 4;
    };

} // namespace autoaim