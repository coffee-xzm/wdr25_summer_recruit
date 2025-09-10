#pragma once

#include <opencv2/core/types.hpp>
#include <vector>

namespace autoaim
{
    // 用于表示自瞄状态的枚举
    enum class SystemState
    {
        SEARCHING, // 搜索目标
        TRACKING,  // 正在跟踪
        LOST       // 目标丢失
    };
    struct state
    {
        double x;
        double y;
        double z;
        double r;
        int system_state; // 0: SEARCHING, 1: TRACKING, 2: LOST
        double vx;
        double vy;
        double vz;
    };
    // 用于存储装甲板信息
    struct Armor
    {
        // 角点
        std::vector<cv::Point2f> corners;
        cv::Point3f position;
        cv::Point3f rvec;
    };

} // namespace autoaim