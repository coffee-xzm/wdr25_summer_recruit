#include <iostream>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include<opencv2/core/eigen.hpp>
#include "big_armor_scale.hpp"
#include <cmath>
std::vector<cv::Point2d> gainpoints(cv::Mat img)//获取灯条角点坐标的函数
{
    cv::Mat imgGau,imgCan,imgero,imgdil,imgthre;
   
    std::vector<cv::Mat> channels;
    cv::split(img, channels);
    cv::Mat img_1 = channels[0] - channels[2];//两通道相减，B-R，突出蓝色特征
    cv::threshold(img_1, imgthre, 93, 255, cv::THRESH_BINARY);//阈值化处理，阈值93是我试了一下改的:)
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::dilate(imgthre,imgdil,kernel);//膨胀

    std::vector<std::vector<cv::Point>> lightContours;

    cv:findContours(imgdil.clone(), lightContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);//存储轮廓
    std::vector<cv::Rect> rect(lightContours.size());
    std::vector<cv::Point2d> xsd;//二位像素点集
    for (int i = 0; i < lightContours.size(); i++)
    {
        int area = cv::contourArea(lightContours[i]);
         //std::cout << area << std::endl;//筛选面积范围用
        
        if (area > 1000 && area <1400)//从上面输出的面积集合里找的面积范围（并不具有普适性，换个图的话，可能还要人工再筛选一下面积范围）
        {
            cv::drawContours(img, lightContours, i, cv::Scalar(255, 0, 0), 3);
            rect[i] = cv::boundingRect(lightContours[i]);
            cv::rectangle(img, rect[i].tl(), rect[i].br(), cv::Scalar(0, 255, 0), 3);//标出来框框
            xsd.push_back(cv::Point2d(rect[i].tl().x + rect[i].width / 2,rect[i].tl().y));
            xsd.push_back(cv::Point2d(rect[i].br().x - rect[i].width / 2,rect[i].br().y));
            //std::cout << "第" << i << "组坐标是" << rect[i].tl().x + rect[i].width / 2 << "," << rect[i].tl().y << "    " << rect[i].br().x - rect[i].width / 2 << "," << rect[i].br().y<< std::endl;
            //std::cout << xsd[xsd.size()-2] << std::endl;
            //std::cout << xsd[xsd.size() -1] << std::endl;
        }
        
    }
    cv::imshow("11", img);
    cv::waitKey(2000);///停一会看看框框
    return xsd;
    }
int main()
{
     ///////////////////////////////////////获取四个灯条交点的像素坐标，并根据已///////////////////////////////////////////////////////////////////////
     cv::Mat img = cv::imread("hero.jpg");
     std::vector<cv::Point2d> xsd = gainpoints(img);
     cv::Point2d tump,tump2,tump3;
     for (int i = 0; i <= 3;i++){
         for (int j = 0; j <= 2;j++){
            if(xsd[j].x>=xsd[j+1].x){
                tump = xsd[j];
                xsd[j] = xsd[j + 1];
                xsd[j + 1] = tump;
            }
         }
     }
     if(xsd[0].y>xsd[1].y){
         tump2 = xsd[0];
         xsd[0] = xsd[1];
         xsd[1] = tump2;
     }
     if(xsd[2].y<xsd[3].y){
         tump3 = xsd[2];
         xsd[2] = xsd[3];
         xsd[3] = tump3;
     } //交换调整顺序，是像素坐标按照左上角为第一个，逆时针旋转的顺序，与所给的世界坐标相对应
         /////////////////////////////////////////相机参数调用///////////////////////////////////////////////////////////////////////
         cv::FileStorage fs("f_mat_and_c_mat.yml", cv::FileStorage::READ);
         cv::Mat F, C;
         fs["F"] >> F; // 内参矩阵
         fs["C"] >> C; // 畸变矩阵

         ////////////////////////////////////////////世界坐标调入////////////////////////////////////////////////////////////////////
         std::vector<cv::Point3d> obj;
         obj = PW_BIG; // 莫名奇妙报错，但已验证不影响运行和值的调用
         /*验证用
         obj= {
                 {-0.115, 0.0265, 0.},
                 {-0.115, -0.0265, 0.},
                 {0.115, -0.0265, 0.},
                 {0.115, 0.0265, 0.}};
         */

         /////////////////////////////////////////////求相机外参/////////////////////////////////////////////////////////////////////
         cv::Mat rVec = cv::Mat::zeros(3, 1, CV_64FC1);
         cv::Mat tVec = cv::Mat::zeros(3, 1, CV_64FC1);
         cv::solvePnP(obj, xsd, F, C, rVec, tVec, false, cv::SOLVEPNP_UPNP);

         std::cout << "旋转向量为" << rVec << std::endl;
         std::cout << "平移向量为" << tVec << std::endl;

         cv::Mat rMatrix;
         cv::Rodrigues(rVec, rMatrix); // 旋转向量变旋转矩阵
         Eigen::Matrix3d r;
         for (int i = 0; i < 3; i++)
         {
             for (int j = 0; j < 3; j++)
             {
                 r(i, j) = rMatrix.at<double>(i, j);
             }
    }///////这里opencv2eigen函数一直报错不能用
    Eigen::Vector3d eulerAngles = r.eulerAngles(2, 1, 0);

 ///////////////////////////////////////////////////输出结果////////////////////////////////////////////////////////////////       
    std::cout << "相机应绕z轴逆时针旋转" << -eulerAngles(0) * 180 / M_PI<<"度"<< std::endl;
    std::cout << "相机应绕y轴逆时针旋转" << -eulerAngles(1) * 180 / M_PI<<"度"<< std::endl;
    std::cout << "相机应绕x轴逆时针旋转" << -eulerAngles(2) * 180 / M_PI <<"度"<<std::endl;
    std::cout << "这样可使相机的平面平行与装甲板的平面" << std::endl;

    /*Eigen::Quaterniond q(-0.0816168, 0.994363, -0.0676645, -0.00122528 );
    Eigen::Vector3d euler = q.toRotationMatrix().eulerAngles(2, 1, 0);
    std::cout << "相机应绕z轴逆时针旋转" << euler(0) *180 / M_PI <<"度"<< std::endl;
    std::cout << "相机应绕y轴逆时针旋转" << euler(1) * 180 / M_PI <<"度"<< std::endl;
    std::cout << "相机应绕x轴逆时针旋转" << euler(2) * 180 / M_PI <<"度"<<std::endl;
    std::cout << "这样可使相机的平面垂直与装甲板的平面" << std::endl;*/

    //求出来验证，发现与给的四元数所转换的角度并不一样，看了半天，没解决:(

    // 题目中说求装甲板姿态，是以相机为参考系，这里所求是世界坐标系下的，再简单变换一下，就是装甲板的姿态
    //再结合相机的参数将平移向量转换为物理单位，即可求出在世界坐标系下相机的位置
   
    return 0;
}



