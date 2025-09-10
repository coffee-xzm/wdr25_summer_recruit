#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
#include <algorithm>
#include <eigen3/Eigen/Geometry>
#include "big_armor_scale.hpp"

using std::vector;
using std::sort;
using std::cout;
using std::endl;
using std::cerr;
using std::to_string;

using cv::Mat;
using cv::FileStorage;
using cv::Point;
using cv::Point2f;
using cv::Point2d;
using cv::Point3d;
using cv::circle;
using cv::putText;
using cv::Scalar;
using cv::Size;
using cv::imread;
using cv::solvePnP;
using cv::Rodrigues;
using cv::waitKey;

using Eigen::Vector3d;
using Eigen::AngleAxisd;
using Eigen::Quaterniond;
using Eigen::Isometry3d;

int main() {
    Mat cameraMatrix, distCoeffs;
    FileStorage fs("f_mat_and_c_mat.yml", FileStorage::READ);
    if (!fs.isOpened()) {
        cerr << "错误：无法打开yml文件！" << endl;
        return 1;
    }
    fs["F"] >> cameraMatrix;
    fs["C"] >> distCoeffs;
    fs.release();

    cout << "相机内参矩阵 (F):\n" << cameraMatrix << endl;
    cout << "畸变系数 (C):\n" << distCoeffs << endl;

    vector<Point3d> objectPoints = PW_BIG;

    cout << "\n对象点 (3D):\n";
    for (const auto& p : objectPoints) {
        cout << p << endl;
    }
    vector<Point2d> imagePoints;
    imagePoints.push_back(cv::Point2d(575.508, 282.175)); // 大致左上角点
    imagePoints.push_back(cv::Point2d(573.93, 331.819));  // 大致左下角点
    imagePoints.push_back(cv::Point2d(764.518, 337.652)); // 大致右下角点
    imagePoints.push_back(cv::Point2d(765.729, 286.741)); // 大致右上角点

    cout << "\n图像点 (2D):\n";
    for (const auto &p : imagePoints) {
        cout << p << endl;
    }

    Mat image = imread("hero.jpg");
    if (!image.empty()) {
        for (size_t i = 0; i < imagePoints.size(); ++i) {
            circle(image, imagePoints[i], 5, cv::Scalar(0, 255, 0), 3);
            putText(image, to_string(i), imagePoints[i], cv::FONT_HERSHEY_SIMPLEX, 1, cv::Scalar(0, 0, 255), 3);
        }
        imshow("Detected Armor Points", image);
        waitKey(0);
    } else {
        cerr << "无法加载图片" << endl;
    }

    Mat rvec_cv, tvec_cv;

    // solvePnP 函数根据3D对象点、2D图像点、相机内参和畸变系数，计算对象在相机坐标系中的姿态（旋转和平移）。
    solvePnP(objectPoints, imagePoints, cameraMatrix, distCoeffs, rvec_cv, tvec_cv, false, cv::SOLVEPNP_ITERATIVE);

    cout << "\n计算得到的姿态:\n";
    cout << "旋转向量 (rvec):\n" << rvec_cv << endl;
    cout << "平移向量 (tvec):\n" << tvec_cv << endl;


    Mat rotationMatrix;
    Rodrigues(rvec_cv, rotationMatrix);
    cout << "旋转矩阵:\n" << rotationMatrix << endl;

    Vector3d rotation_axis_eigen(rvec_cv.at<double>(0), rvec_cv.at<double>(1), rvec_cv.at<double>(2));
    double rotation_angle_eigen = rotation_axis_eigen.norm();
    if (rotation_angle_eigen > 1e-6) {
        rotation_axis_eigen.normalize();
    } else {
        rotation_axis_eigen = Vector3d::UnitZ();
    }

    // 转为Eigen格式

    AngleAxisd angle_axis_eigen(rotation_angle_eigen, rotation_axis_eigen);
    Quaterniond quaternion_eigen(angle_axis_eigen);
    Vector3d translation_eigen(tvec_cv.at<double>(0), tvec_cv.at<double>(1), tvec_cv.at<double>(2));
    Isometry3d pose_eigen = Isometry3d::Identity();

    pose_eigen.rotate(quaternion_eigen);
    pose_eigen.pretranslate(translation_eigen);

    cout << "\n计算得到的姿态 (Eigen 格式):\n";
    cout << "旋转 (四元数):\n" << "w: " << quaternion_eigen.w() << ", x: " << quaternion_eigen.x() << ", y: " << quaternion_eigen.y() << ", z: " << quaternion_eigen.z() << endl;
    cout << "平移 (Vector3d):\n" << translation_eigen.transpose() << endl;
    cout << "完整姿态 (Isometry3d 4x4 齐次变换矩阵):\n" << pose_eigen.matrix() << endl;

    return 0;
}