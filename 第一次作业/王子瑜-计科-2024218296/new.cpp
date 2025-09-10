#include<eigen3/Eigen/Dense>
#include <opencv2/opencv.hpp>
#include<vector>
#include<iostream>
#include<opencv2/core/eigen.hpp>
#include<Eigen/Geometry>
using namespace cv;
using namespace std;
using namespace Eigen;


int main(){
   /* Mat bgr_img;
    Mat gray_img;
    Mat bi_img;
    bgr_img=imread("hero.jpg");
    cvtColor(bgr_img,gray_img,COLOR_BGR2GRAY);
    threshold(gray_img,bi_img,120,255,THRESH_BINARY);
    imshow("bi",bi_img);
    vector<vector<Point>> contours;
    findContours(bi_img,contours,RETR_EXTERNAL,CHAIN_APPROX_NONE);
    Mat drawcontours = bgr_img.clone();*/
    Mat rvec,tvec;
    //特征点的3D坐标（物体坐标系下）
vector<Point3d> objectPoints;
objectPoints.push_back(Point3d(-0.115, 0.0265, 0));     
objectPoints.push_back(Point3d(-0.115, -0.0265, 0));   
objectPoints.push_back(Point3d(0.115, -0.0265, 0));     
objectPoints.push_back(Point3d(0.115, 0.0265, 0));

// 图像中的2D像素坐标
vector<Point2d> imagePoints;
imagePoints.push_back(Point2d(575.508,282.175));    
imagePoints.push_back(Point2d(573.93,331.819));    
imagePoints.push_back(Point2d(764.518,337.652));    
imagePoints.push_back(Point2d(765.729,286.741));    



// 相机内参矩阵
Mat cameraMatrix = (Mat_<double>(3, 3) << 
    1.4142055480888289e+03, 0, 6.5792667877101735e+02,
    0,1.4137212634286254e+03, 4.0455967287503142e+02, 
    0, 0, 1);
    

// 畸变系数
Mat distCoeffs = (Mat_<double>(1, 5) << 0, 0, 0, 0, 0);  // 假设无畸变
// 调用solvePnP，使用默认迭代算法
solvePnP(
    objectPoints,  // 物体3D点
    imagePoints,   // 图像2D点
    cameraMatrix,  // 相机内参
    distCoeffs,    // 畸变系数
    rvec,          // 输出旋转向量
    tvec,          // 输出平移向量
    false,         // 不使用初始猜测
    SOLVEPNP_ITERATIVE  // 算法选择（默认迭代法）
);
Mat R;
Rodrigues(rvec, R);  // R为旋转矩阵
Matrix3d e_R;
cv2eigen(R,e_R);
Quaterniond q(e_R);
cout<<q<<endl;
    waitKey(0);
    return 0;
}