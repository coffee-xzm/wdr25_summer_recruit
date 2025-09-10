#include "tasks/detector.hpp"
#include "tools/img_tools.hpp"
#include "fmt/core.h"

// clang-format off
// clang-format on

static const double LIGHTBAR_LENGTH = 0.0265; // 灯条长度    单位：米
static const double ARMOR_WIDTH = 0.115;     // 装甲板宽度  单位：米


static const std::vector<cv::Point3f> object_points {
    {-ARMOR_WIDTH/2,-LIGHTBAR_LENGTH/2, 0 },  // 点 1
    { ARMOR_WIDTH/2,-LIGHTBAR_LENGTH/2, 0 },  // 点 2
    { ARMOR_WIDTH/2, LIGHTBAR_LENGTH/2, 0 },  // 点 3
    {-ARMOR_WIDTH/2, LIGHTBAR_LENGTH/2, 0 }   // 点 4
};



int main(int argc, char *argv[])
{
    cv::FileStorage fs("f_mat_and_c_mat.yml",cv::FileStorage::READ);
    cv::Mat camera_matrix,distort_coeffs;
    fs["F"]>>camera_matrix;
    fs["C"]>>distort_coeffs;

    auto_aim::Detector detector;

    // cv::VideoCapture cap("video.avi");
    // cv::Mat img;
    cv::Mat img=cv::imread("hero.jpg");

    while (true)
    {
        if (img.empty()) // 读取失败 或 视频结尾
            break;

        auto armors = detector.detect(img);

        if (!armors.empty())
        {
            auto armor = armors.front();           
            tools::draw_points(img, armor.points); 

            std::vector<cv::Point2f> img_points
            {
                armor.left.top,
                armor.right.top,
                armor.right.bottom,
                armor.left.bottom
            };
            
            cv::Mat rvec, tvec;
            cv::solvePnP(object_points,img_points,camera_matrix,distort_coeffs,rvec,tvec);

            tools::draw_text(img, fmt::format("tvec:  x{: .2f} y{: .2f} z{: .2f}",tvec.at<double>(0),tvec.at<double>(1),tvec.at<double>(2)), cv::Point2f(10, 60), 1.7, cv::Scalar(0, 255, 255), 3);
            tools::draw_text(img, fmt::format("rvec:  x{: .2f} y{: .2f} z{: .2f}",rvec.at<double>(0),rvec.at<double>(1),rvec.at<double>(2)), cv::Point2f(10, 120), 1.7, cv::Scalar(0, 255, 255), 3);
            
            cv::Mat rmat;
            cv::Rodrigues(rvec,rmat);
            double yaw = std::atan2(rmat.at<double>(0,2),rmat.at<double>(2,2));
            double pitch = -std::asin(rmat.at<double>(1,2));
            double roll = std::atan2(rmat.at<double>(1,0),rmat.at<double>(1,1));
            tools::draw_text(img, fmt::format("euler angles:  yaw{: .2f} pitch{: .2f} roll{: .2f}",yaw*57.3,pitch*57.3,roll*57.3), cv::Point2f(10, 180), 1.7, cv::Scalar(0, 255, 255), 3);
   
        }

        cv::imshow("press q to quit", img);
        cv::waitKey(0)=='q';
            fs.release();
            break; 
    }

    cv::destroyAllWindows();
    return 0;
}