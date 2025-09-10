#include "rclcpp/rclcpp.hpp"
#include "my_interface/msg/target_result.hpp"
#include <opencv2/opencv.hpp>
#include <Eigen/Geometry>
#include <iostream>
#include <cmath>

#include <memory>
#include <Eigen/Dense>
#include "cv_bridge/cv_bridge.h"
#include "sensor_msgs/msg/image.hpp"

using std::placeholders::_1;


//跟踪

//求装甲板旋转角的函数
double armorAngle(const cv::Mat& rvec){
    // 1. rvec -> 3×3 旋转矩阵
    cv::Mat R;
    Rodrigues(rvec, R);          // R 是 64F

    // 2. 装甲板自身 Y 轴（竖直向上）在板坐标系是 (0,1,0)
    const cv::Vec3d y_board(0, 1, 0);

    // 3. 转到相机坐标系：vy = R * y_board
    cv::Mat vy_mat = R * y_board;
    cv::Vec3d vy;
    vy_mat.convertTo(vy, CV_64F);

    // 4. 投影到水平面（X-Z），去掉 Y 分量
    cv::Vec3d vy_horiz(vy[0], 0.0, vy[2]);
    if (norm(vy_horiz) < 1e-6)   // 完全竖直，角度 0
        return 0.0;

    // 5. 与相机 Z 轴夹角
    cv::Vec3d z_cam(0, 0, 1);
    double cosTheta = vy_horiz.dot(z_cam) / norm(vy_horiz);  // [-1,1]
    double yaw = std::acos(cosTheta) * 180.0 / CV_PI;        // 0~180

    // 6. 判断左右：vy.x > 0 为负方向（按右手定则）
    if (vy[0] > 0) yaw = -yaw;

    return yaw;                  // 单位度
}


class  Predicter :public rclcpp::Node
{
private:
    rclcpp::Subscription<my_interface::msg::TargetResult>::SharedPtr sub_target;
    cv::Mat camera_matrix;
    //定义灯条坐标（小装甲板）
    const std::vector<cv::Point3d> PW_SMALL{
    {-0.0675,  0.0265, 0.0},
    {-0.0675, -0.0265, 0.0},
    { 0.0675, -0.0265, 0.0},
    { 0.0675,  0.0265, 0.0}
    };

    //定义相机位姿
    Eigen::Quaterniond camera_q=Eigen::Quaterniond(1,0,0,0);
    Eigen::Vector3d camera_t=Eigen::Vector3d(2.0, 1.0, 3.0);
    cv::KalmanFilter kf;
    double dt=0.156;    //单位：秒
    int trackstatus=0;    //检测到目标的帧数
    int losestatus=0;    //失去目标的帧数
    int maxlost=5;
    double fx,fy,cx,cy;
    double xo,yo,zo;
    double temp_x,temp_y;    //暂存上一次目标像素坐标
    double out_x,out_y;
    int B,G,R;    //控制颜色，指示目标是否有变化


    void changecolor(){
        B=G;
        G=R;
        R=B;
    }

    void predict(const my_interface::msg::TargetResult::SharedPtr msg){
        cv::Mat r;
        cv::Mat t;
        cv::Mat k;

        auto img=std::make_shared<sensor_msgs::msg::Image>(msg->image);
        cv::Mat cv_img = cv_bridge::toCvShare(img,"bgr8")->image;

        //提取一个目标：矩形最大的
        cv::Point2f target_p;
        int tag=0;    //指示主要目标在目标数组中的位置
        int tag_1=-1;
        float max_area=0;
        for(auto &c:msg->centers){
            float area=msg->w_h_a[(tag_1+1)*3]*msg->w_h_a[(tag_1+1)*3+1];
            if(area>max_area){
                max_area=area;
                target_p.x=c.x;
                target_p.y=c.y;
                tag=tag_1+1;
            }
            tag_1++;
        }
        if(tag_1>=0){
            if(trackstatus!=0&&losestatus>0){    //盲猜中
                //判断是否跳变
                if(abs(target_p.x-out_x)>350||abs(target_p.y-out_y)>200){
                    out_x=0;
                    out_y=0;
                    trackstatus=0;
                    losestatus=0;
                    changecolor();
                }
                losestatus=0;    //重置失踪帧数
            }
            else if(trackstatus!=0&&losestatus==0){    //正常跟踪中
                if(abs(target_p.x-out_x)>350||abs(target_p.y-out_y)>200){
                    out_x=0;
                    out_y=0;
                    trackstatus=0;
                    losestatus=0;
                    changecolor();
                }
            }
        }
        if(tag_1==-1&&trackstatus==0){    
            return;
        }
        else if(tag_1==-1&&trackstatus!=0){
            losestatus++;
            if(losestatus>maxlost){
                losestatus=0;
                trackstatus=0;
                out_x=0;
                out_y=0;
                changecolor();

                return;
            }
            //只预测
            kf.predict();
            cv::Mat out=kf.measurementMatrix*kf.statePost;
            out_x=out.ptr<double>(0)[0]/out.ptr<double>(2)[0];
            out_y=out.ptr<double>(1)[0]/out.ptr<double>(2)[0];
            
            cv::Point2d pp(out_x,out_y);
            cv::circle(cv_img,pp,10,cv::Scalar(B,G,R),-1);
            cv::imshow("显示",cv_img);
            cv::waitKey(1);
            return;

        }
        //solvepnp部分
        //计算四个角点坐标
        std::vector<cv::Point2d> cons;
        cv::Point2d temp_p;
        temp_p.x=msg->contours[tag*4].x;
        temp_p.y=msg->contours[tag*4].y;
        cons.push_back(temp_p);
        temp_p.x=msg->contours[tag*4+1].x;
        temp_p.y=msg->contours[tag*4+1].y;
        cons.push_back(temp_p);
        temp_p.x=msg->contours[tag*4+2].x;
        temp_p.y=msg->contours[tag*4+2].y;
        cons.push_back(temp_p);
        temp_p.x=msg->contours[tag*4+3].x;
        temp_p.y=msg->contours[tag*4+3].y;
        cons.push_back(temp_p);

        cv::solvePnP(PW_SMALL,cons,camera_matrix,cv::Mat::zeros(4, 1, CV_64F),r,t);
        //将旋转向量r转为四元数
        Eigen::Quaterniond q(
            Eigen::AngleAxisd(
                cv::norm(r),            // 旋转角 θ（弧度）
                Eigen::Vector3d(
                    r.at<double>(0),    // 轴的 x 分量
                    r.at<double>(1),    // 轴的 y 分量
                    r.at<double>(2)     // 轴的 z 分量
                ).normalized()             // 把轴向量变成单位向量
            )
        );

        

        // std::cout<< q <<std::endl;
        // std::cout<< t.t() <<std::endl;

        //扩展卡尔曼滤波处理跟踪
        double ha_x,ha_y,ha_z,bx,by,bz;
        //首次检测到目标：
        if(trackstatus==0){    
            trackstatus++;
            //初始化
            
            //求一开始的角度a
            double a0=armorAngle(r);
            //x,y,z,a,va,vy,vz,va,1，暂时将速度初始化为零
            double x0=t.at<double>(0);
            double y0=t.at<double>(1);
            double z0=t.at<double>(2);

            double sin_a=std::sin(a0);
            double cos_a=std::cos(a0);
            
            // double zc=-xo*std::sin(a0)+zo*std::cos(a0)+z0;

            kf.statePost=(cv::Mat_<double>(9,1)<<
                        x0,y0,z0,a0,0,0,0,0,1);
            //观测矩阵H       
            ha_x=fx*(-xo*sin_a+zo*cos_a)+cx*(-xo*cos_a-zo*sin_a);
            ha_y=cy*(-xo*cos_a-zo*sin_a);
            ha_z=(-xo*cos_a-zo*sin_a);
            bx=fx*(xo*cos_a+zo*sin_a)+cx*(-xo*sin_a+zo*cos_a)-a0*ha_x;
            by=cy*(-xo*sin_a+zo*cos_a)-a0*ha_y;
            bz=-xo*sin_a+zo*cos_a-a0*ha_z;

            kf.measurementMatrix=(cv::Mat_<double>(3,9)<<
                        fx,0,cx,ha_x,0,0,0,0,bx,
                        0,fy,cy,ha_y,0,0,0,0,by,
                        0,0,1,ha_z,0,0,0,0,bz);


            cv::Mat out=kf.measurementMatrix*kf.statePost;
            out_x=out.ptr<double>(0)[0]/out.ptr<double>(2)[0];    //像素坐标
            out_y=out.ptr<double>(1)[0]/out.ptr<double>(2)[0];

            //测试1,看看H是否能正确表示x到z的映射
            // cv::Mat temp=kf.measurementMatrix*kf.statePost;
            // double xx=temp.ptr<double>(0)[0]/zc;
            // double yy=temp.ptr<double>(1)[0]/zc;
            // cv::Point2d pp(xx,yy);
            // cv::circle(cv_img,pp,8,cv::Scalar(255,0,255),-1);
            // std::cout<<a0<<std::endl;
            // std::cout<<temp.ptr<double>(0)[0]<<","<<temp.ptr<double>(1)[0]<<std::endl;
            // std::cout<<zc<<std::endl;
            // 打印关键数值，判断是否异常
            // std::cout << "solvePnP t向量（米）：x0=" << x0 << ", y0=" << y0 << ", z0=" << z0 << std::endl;
            // std::cout << "相机内参：fx=" << fx << ", cx=" << cx << ", fy=" << fy << ", cy=" << cy << std::endl;
            // 直接用针孔模型计算像素坐标（跳过H矩阵，验证原始数据）
            // double xx_raw = fx * (x0 / z0) + cx;
            // double yy_raw = fy * (y0 / z0) + cy;
            // cv::Point2d pp_raw(xx_raw,yy_raw);
            // cv::circle(cv_img,pp_raw,8,cv::Scalar(255,0,255),-1);
            // std::cout << "原始像素坐标（跳过H）：xx=" << xx_raw << ", yy=" << yy_raw << std::endl;

        }
        else{
            cv::Mat pred = kf.predict();

            
            double a0=kf.statePre.ptr<double>(3)[0];    //先验估计角度
            double sin_a=std::sin(a0);
            double cos_a=std::cos(a0);
            
            
            //观测矩阵H
            ha_x=fx*(-xo*sin_a+zo*cos_a)+cx*(-xo*cos_a-zo*sin_a);
            ha_y=cy*(-xo*cos_a-zo*sin_a);
            ha_z=(-xo*cos_a-zo*sin_a);
            bx=fx*(xo*cos_a+zo*sin_a)+cx*(-xo*sin_a+zo*cos_a)-a0*ha_x;
            by=cy*(-xo*sin_a+zo*cos_a)-a0*ha_y;
            bz=-xo*sin_a+zo*cos_a-a0*ha_z;

            kf.measurementMatrix=(cv::Mat_<double>(3,9)<<
                        fx,0,cx,ha_x,0,0,0,0,bx,
                        0,fy,cy,ha_y,0,0,0,0,by,
                        0,0,1,ha_z,0,0,0,0,bz);
            
            // 更新
            double real_z0=t.at<double>(2);
            double real_a=armorAngle(r);
            double real_zc=-xo*std::sin(real_a)+zo*std::cos(real_a)+real_z0;
            cv::Mat z=(cv::Mat_<double>(3,1)<<target_p.x*real_zc,target_p.y*real_zc,real_zc);
            cv::Mat corr = kf.correct(z);

            //提取后验估计值
            cv::Mat out=kf.measurementMatrix*kf.statePost;
            out_x=out.ptr<double>(0)[0]/out.ptr<double>(2)[0];
            out_y=out.ptr<double>(1)[0]/out.ptr<double>(2)[0];

        }

        //画预测点
        if(out_x!=0&&out_y!=0){
            cv::Point2d pp(out_x,out_y);
            cv::circle(cv_img,pp,10,cv::Scalar(B,G,R),-1);
        }

        //标出角点
        for(auto &con:cons){
            cv::circle(cv_img,con,5,cv::Scalar(0,255,0),-1);
        }
        cv::circle(cv_img,cons[0],7,cv::Scalar(255,0,0),-1);
        cv::circle(cv_img,target_p,5,cv::Scalar(0,255,0),-1);
        
        cv::imshow("显示",cv_img);
        cv::waitKey(1);

    }

public:
   Predicter(const std::string &name):Node(name){
    RCLCPP_INFO(this->get_logger(),"%s已启动",name.c_str());
    B=255;
    G=0;
    R=255;
    temp_x=-400;
    temp_y=-400;
    out_x=0;
    out_y=0;
    camera_matrix=(cv::Mat_<double>(3, 3) <<
    2339.54507, 0.,        732.44499,
    0.,        2336.57684, 517.81995,
    0.,        0.,         1.);
    
    kf.init(9,3,0,CV_64F);
    //状态转移矩阵F
    kf.transitionMatrix=(cv::Mat_<double>(9,9)<<
                        1,0,0,0,dt,0,0,0,0,
                        0,1,0,0,0,dt,0,0,0,
                        0,0,1,0,0,0,dt,0,0,
                        0,0,0,1,0,0,0,dt,0,
                        0,0,0,0,1,0,0,0,0,
                        0,0,0,0,0,1,0,0,0,
                        0,0,0,0,0,0,1,0,0,
                        0,0,0,0,0,0,0,1,0,
                        0,0,0,0,0,0,0,0,1);
    //P
    kf.errorCovPost = cv::Mat::eye(9,9,CV_64F) * 1e-2f;      // 先整体放大
    // 对速度维度再放大
    kf.errorCovPost.at<double>(5,5) = 1e-1f;
    kf.errorCovPost.at<double>(6,6) = 1e-1f;
    kf.errorCovPost.at<double>(7,7) = 1e-1f;
    kf.errorCovPost.at<double>(8,8) = 1e-4f;
    //Q
    double q_pos = 1e-2f;          
    double q_vel = 1;          
    cv::setIdentity(kf.processNoiseCov, q_pos);
    for (int i = 4; i < 8; ++i)   // 速度维度
        kf.processNoiseCov.at<double>(i,i) = q_vel;
    kf.processNoiseCov.at<double>(8,8)=1e-6f;
    //R
    double r = 36;
    cv::setIdentity(kf.measurementNoiseCov, r);
    kf.measurementNoiseCov.at<double>(2,2)=1e-6f;

    //跟踪物体坐标系的原点，故都为0
    xo=0;
    yo=0;
    zo=0;



    fx= camera_matrix.ptr<double>(0)[0];
    fy= camera_matrix.ptr<double>(1)[1];
    cx= camera_matrix.ptr<double>(0)[2];
    cy= camera_matrix.ptr<double>(1)[2];

    
    
    //接受话题 /target_msg
    sub_target=this->create_subscription<my_interface::msg::TargetResult>("target_msg",10,std::bind(&Predicter::predict,this,_1));
    cv::namedWindow("显示", cv::WINDOW_NORMAL);
    cv::resizeWindow("显示",640,480);
    
   }

};



 

int main(int argc,char** argv){
    rclcpp::init(argc,argv);

    auto node=std::make_shared<Predicter>("node3");

    rclcpp::spin(node);

    rclcpp::shutdown();
    
    return 0;

}

//可能的错误，程序逻辑有误。矩阵映射有误，参数设置