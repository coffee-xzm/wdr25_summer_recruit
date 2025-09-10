#include <iostream>
#include <opencv2/opencv.hpp>
#include "/home/hsx/homework2/include/big_armor_scale.hpp"  //用的都是绝对路径
#include <vector>
using namespace std;


int main() {
    //创建读取
    cv::FileStorage fs("/home/hsx/homework2/data/f_mat_and_c_mat.yml",cv::FileStorage::READ);

    //开始读取矩阵
    cv::Mat f_m,c_m;
    fs["F"]>>f_m;
    fs["C"]>>c_m;

    //测试1
    // cout<<"f_m="<<f_m<<endl;
    // cout<<"c_m="<<c_m<<endl;

    //灯条角点
    vector<cv::Point2d> PC={
        {575.508, 282.175},
        {573.93, 331.819},
        {764.518, 337.652},
        {765.729, 286.741}
    };

    //solvepnp部分
    cv::Mat r;
    cv::Mat t;
    cv::solvePnP(PW_BIG,PC,f_m,c_m,r,t);

    //测试2
    //cout<<"r="<<r<<endl;
    //cout<<"t="<<t<<endl;
    

    return 0;
}