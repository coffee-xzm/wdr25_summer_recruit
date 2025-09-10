#ifndef ARMOR_DETECTOR_HPP
#define ARMOR_DETECTOR_HPP

#include <opencv2/opencv.hpp>
#include <vector>

struct Armor {
    cv::Rect rect;  // 装甲板外接矩形
    cv::Point2f center;     // 中心点
};

class ArmorDetector {
public:
    ArmorDetector();
    std::vector<cv::RotatedRect> last_lightbars_;

    // 主检测函数：输入 BGR 图像，返回检测到的装甲板
    std::vector<Armor> detect(const cv::Mat &frame);

private:
    // 灯条配对生成装甲板
    std::vector<Armor> pairLightBars(const std::vector<cv::RotatedRect> &lightbars);
};

#endif