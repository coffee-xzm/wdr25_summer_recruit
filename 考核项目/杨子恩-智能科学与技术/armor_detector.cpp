#include "armor_detector.hpp"
#include <algorithm>

ArmorDetector::ArmorDetector() {
    
}
std::vector<Armor> ArmorDetector::detect(const cv::Mat &frame) {
    std::vector<Armor> result;

       cv::Mat imgthre, imgdil;
        std::vector<cv::Mat> channels;
        cv::split(frame,channels);
        cv::Mat img_1 = channels[0] - channels[2];
        cv::threshold(img_1, imgthre, 93, 255, cv::THRESH_BINARY);//阈值化处理，阈值93是我试的:)
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
        cv::dilate(imgthre,imgdil,kernel);//膨胀
    // 找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(imgdil, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    std::vector<cv::RotatedRect> lightbars;//灯条列表
    for (auto &c : contours) {
        if (cv::contourArea(c) < 50) continue; // 过滤小噪点
        cv::RotatedRect rrect = cv::minAreaRect(c);

        float w = std::min(rrect.size.width, rrect.size.height);
        float h = std::max(rrect.size.width, rrect.size.height);
        float ratio = w / h;

        // 灯条长宽比过滤
        if (ratio >= 0.08 && ratio <= 0.4) {
            lightbars.push_back(rrect);
        }
    }
    last_lightbars_ = lightbars;//记录灯条

    // 灯条配对生成装甲板
    result = pairLightBars(lightbars);

    return result;
}

std::vector<cv::Point2f> getRectVertices(const cv::RotatedRect& rect) {
    std::vector<cv::Point2f> vertices(4);
    rect.points(vertices.data());
    return vertices;
}
 bool containsOther(size_t i, size_t j, const std::vector<cv::RotatedRect> &lightbars)
{   
                std::vector<cv::Point2f> vertices1 = getRectVertices(lightbars[i]);
                std::vector<cv::Point2f> vertices2 = getRectVertices(lightbars[j]);
                std::vector<cv::Point2f> allVertices = vertices1;
                allVertices.insert(allVertices.end(), vertices2.begin(), vertices2.end());
                cv::RotatedRect enclosingRect = cv::minAreaRect(allVertices);
                auto bounding_rect = cv::boundingRect(getRectVertices(enclosingRect));

                for(const auto& test:lightbars ){
                    if(test.center==lightbars[i].center||test.center==lightbars[j].center)
                        continue;
                    if (bounding_rect.contains(test.center)){
                        return true;
                    }
                }
                return false;
            }
        //将旋转矩形换成矩形后，检测两个灯条是否相邻
        /*bool containsOther(cv::Rect rect_1, cv::Rect rect_2, const std::vector<cv::RotatedRect> &lightbars){
            cv::Point2f top_1 = {rect_1.x + rect_1.width / 2, rect_1.y};
            cv::Point2f top_2 = {rect_2.x + rect_2.width / 2, rect_2.y};
            cv::Point2f bottom_1 = {rect_1.x + rect_1.width / 2, rect_1.y+rect_1.height};
            cv::Point2f bottom_2 = {rect_2.x + rect_2.width / 2, rect_2.y+rect_2.height};
            auto points = std::vector<cv::Point2f>{top_1,top_2,bottom_1,bottom_2};
            auto bounding_rect = cv::boundingRect(points);
            for (const auto & test_light : lightbars) {
    cv::Rect rect_3 = cv::Rect(test_light.center.x - test_light.size.width / 2, test_light.center.y -test_light.size.height / 2,test_light.size.width,test_light.size.height );
    if (rect_3.x == rect_1.x && rect_3.y == rect_1.y) continue;
    if (rect_3.x == rect_2.x && rect_3.y == rect_2.y) continue;
            cv::Point2f top = {rect_3.x + rect_3.width / 2, rect_3.y};
            cv::Point2f bottom = {rect_3.x + rect_3.width / 2, rect_3.y + rect_3.height};
            cv::Point2f center = {rect_3.x + rect_3.width / 2, rect_3.y + rect_3.height/2};
    if (
        bounding_rect.contains(top) || bounding_rect.contains(bottom) ||
        bounding_rect.contains(center))
    {
        return true;
    }
  }

  return false;
}
*/

std::vector<Armor> ArmorDetector::pairLightBars(const std::vector<cv::RotatedRect> &lightbars) {
    std::vector<Armor> armors, armors_;
    size_t N = lightbars.size();
    if (N < 2) return armors;
    for (size_t i = 0; i < N; i++)
    {
        for (size_t j = i + 1; j < N; j++) {
            const auto &lb1 = lightbars[i];
            const auto &lb2 = lightbars[j];
            //cv::Rect rect_1 = cv::Rect(lb1.center.x - lb1.size.width / 2, lb1.center.y -lb1.size.height / 2,lb1.size.width,lb1.size.height );
            //cv::Rect rect_2 = cv::Rect(lb2.center.x - lb2.size.width / 2, lb2.center.y - lb2.size.height / 2,lb2.size.width,lb2.size.height);
            
            //灯条对是否相邻
            if (containsOther(i, j, lightbars))
            {continue;}

            //限定装甲板角度
            cv::Point2f diff = lb1.center - lb2.center;
            float angle = std::abs(std::atan(diff.y / diff.x)) / CV_PI * 180;
             bool angle_ok = angle < 35;
             if(!angle_ok){continue;}

            //2.计算中心点与高度
            cv::Point2f c1 = lb1.center;
            cv::Point2f c2 = lb2.center;
            float dist = cv::norm(c1 - c2);  // 两个灯条中心距离
            float avg_height = (lb1.size.height + lb2.size.height) / 2.0f;  // 平均高度

            //3.计算装甲板长宽比
            float armor_width = dist;          // 装甲板宽度：灯条间距
            float armor_height = avg_height;   // 装甲板高度：平均高度
            float wh_ratio = armor_width / armor_height;

            //4. 筛选
            if (wh_ratio < 0.6f) continue;                   // 最小长宽比
            if (dist / armor_height < 0.8f || dist / armor_height > 3.2f) continue; // 中心距离与高度比

            //3.构造装甲板候选区域
            cv::Point2f pts1[4], pts2[4];
            lb1.points(pts1);
            lb2.points(pts2);
            std::vector<cv::Point2f> all_pts;
            all_pts.insert(all_pts.end(), pts1, pts1 + 4);
            all_pts.insert(all_pts.end(), pts2, pts2 + 4);

            cv::RotatedRect armor_rrect = cv::minAreaRect(all_pts);
            cv::Rect armor_rect = cv::Rect(armor_rrect.center.x - armor_rrect.size.width / 2, armor_rrect.center.y - armor_rrect.size.height / 2,armor_rrect.size.width,armor_rrect.size.height );
            //5.保存结果
            Armor armor;
            armor.rect = armor_rect;
            armor.center = (c1 + c2) * 0.5f;
            armors.push_back(armor);
        }
    }
    return armors;
}

